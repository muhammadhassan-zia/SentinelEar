// ============================================================
// SentinelEar - WOKWI SIMULATION VERSION
// ESP32 + MPU6050 (real sim) + SSD1306 OLED (0.96"/0.98" I2C) + LEDs
// + Buzzer + Button + 2 Potentiometers (SIM: force sensor, SIM: mic level)
//
// This keeps the FULL state machine, mount check, baseline check,
// calibration, learning mode, distance-based fault detection,
// fault naming, and Telegram alerts identical to the real design.
//
// SUBSTITUTIONS FOR SIMULATION (Wokwi has no INMP441 / FSR parts):
//   - Force sensor  -> Potentiometer on GPIO34 (same analogRead logic)
//   - INMP441 mic   -> Potentiometer on GPIO35 (turn it to fake a
//                       louder/quieter machine sound). Real FFT
//                       frequency analysis needs real audio hardware,
//                       so freqRatio is fixed to 1.0 here.
//
// On real hardware, swap back to the FSR + INMP441 pin/code blocks
// from the main guide (Part B, section 5) and delete the "SIM:" bits.
//
// PIN MAPPING UPDATED for real 30-pin ESP32 DevKit V1 board:
//   - Yellow LED moved from D16 -> D19 (D16 is not broken out on this board)
//   - Red LED moved from D17 -> D18 (D17 is not broken out on this board)
// ============================================================
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>

// ---------- USER CONFIG ----------
const char* WIFI_SSID     = "Wokwi-GUEST";   // Wokwi's free simulated internet
const char* WIFI_PASSWORD = "";              // no password needed
const char* BOT_TOKEN     = "YOUR_BOT_TOKEN"; // real token -> real Telegram messages work in sim!
const char* CHAT_ID       = "YOUR_CHAT_ID";
float MOTOR_SPEED_HZ      = 50.0;
// ----------------------------------

// ---------- PIN MAP (real 30-pin ESP32 DevKit V1) ----------
#define FORCE_PIN 34   // SIM: potentiometer stands in for the FSR
#define MIC_PIN   35   // SIM: potentiometer stands in for INMP441 level
#define BUTTON_PIN 27
#define LED_GREEN 4
#define LED_YELLOW 19  // was 16 - not broken out on this board
#define LED_RED 18     // was 17 - not broken out on this board
#define BUZZER_PIN 26
// -------------------------------------------

#define NUM_FEATURES 5   // vibRMS, crestFactor, kurtosis, audioLevel, freqRatio
#define MAX_REF_EXAMPLES 15
#define LEARNING_MODE_MS (48UL * 60UL * 60UL * 1000UL) // 48 hours (shorten below for testing)
#define SIM_LEARNING_MODE_MS (60UL * 1000UL)            // 60s override so you can actually watch it finish in sim

Adafruit_MPU6050 mpu;
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);
WiFiClientSecure secured_client;
UniversalTelegramBot bot(BOT_TOKEN, secured_client);

enum State { MOUNT_CHECK, BASELINE_CHECK, CALIBRATING, LEARNING_MODE, MONITORING, WARNING_STATE, CRITICAL_STATE, MOUNT_DEGRADED };
State currentState = MOUNT_CHECK;

float featMean[NUM_FEATURES];
float featStd[NUM_FEATURES];
float mountFingerprint[NUM_FEATURES];
struct RefExample { float feat[NUM_FEATURES]; String label; };
RefExample refExamples[MAX_REF_EXAMPLES];
int refCount = 0;
float longTermAvg[NUM_FEATURES];
bool longTermInit = false;
unsigned long calibrationTimestamp = 0;
unsigned long lastCheck = 0;
const unsigned long CHECK_INTERVAL = 3000; // faster in sim so you're not waiting forever
bool machineWasOff = false;

void setup() {
  Serial.begin(115200);
  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  Wire.begin(21, 22);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED not found!");
    while (1) delay(10);
  }
  display.setTextColor(SSD1306_WHITE);
  display.clearDisplay();
  display.display();

  if (!mpu.begin()) {
    showMessage("MPU6050 ERROR", "");
    while (1) delay(10);
  }

  connectWiFi();
  showMessage("SentinelEar", "SIM starting...");
  delay(1200);
  currentState = MOUNT_CHECK;
}

void loop() {
  switch (currentState) {
    case MOUNT_CHECK:      runMountCheck();          break;
    case BASELINE_CHECK:   runBaselineHealthCheck();  break;
    case CALIBRATING:      runCalibration();          break;
    case LEARNING_MODE:    runLearningMode();         break;
    case MONITORING:       runMonitoring();           break;
    case WARNING_STATE:    runMonitoring();           break;
    case CRITICAL_STATE:   runMonitoring();           break;
    case MOUNT_DEGRADED:   runMountCheck();           break;
  }
  checkButton();
}

// ---- SIM: read "mic" level from potentiometer instead of I2S ----
float getAudioLevelSim() {
  return (float)analogRead(MIC_PIN); // 0-4095, same range as a real I2S level reading
}

void extractFeatures(float* out) {
  sensors_event_t a, g, temp;
  float sumSq = 0, sumAbs = 0, peakVal = 0;
  const int N = 40;
  float samples[N];
  for (int i = 0; i < N; i++) {
    mpu.getEvent(&a, &g, &temp);
    float mag = sqrt(a.acceleration.x * a.acceleration.x +
                      a.acceleration.y * a.acceleration.y +
                      a.acceleration.z * a.acceleration.z);
    samples[i] = mag;
    sumSq += mag * mag;
    sumAbs += mag;
    if (mag > peakVal) peakVal = mag;
    delay(5);
  }
  float mean = sumAbs / N;
  float rms = sqrt(sumSq / N);
  float crest = (rms > 0) ? (peakVal / rms) : 0;
  float m2 = 0, m4 = 0;
  for (int i = 0; i < N; i++) {
    float d = samples[i] - mean;
    m2 += d * d;
    m4 += d * d * d * d;
  }
  m2 /= N; m4 /= N;
  float kurtosis = (m2 > 0) ? (m4 / (m2 * m2)) : 0;

  float audioLevel = getAudioLevelSim();
  float freqRatio = 1.0; // SIM: no real FFT without actual audio hardware

  out[0] = rms;
  out[1] = crest;
  out[2] = kurtosis;
  out[3] = audioLevel;
  out[4] = freqRatio;
}

void runMountCheck() {
  int forceVal = analogRead(FORCE_PIN); // SIM: potentiometer stands in for FSR
  float f[NUM_FEATURES];
  extractFeatures(f);
  float vibQuality = 1.0 - min(fabs((f[1] / 3.0) - 1.0), 1.0);
  bool pressureOK = forceVal > 1200;
  bool vibrationOK = vibQuality > 0.5;

  if (pressureOK && vibrationOK) {
    if (calibrationTimestamp > 0 && !fingerprintMatches(f)) {
      showMessage("Position changed?", "Recalibrate advised");
      bot.sendMessage(CHAT_ID, "Mount position may have changed since calibration. Recommend recalibrating.", "");
      setLED(LOW, HIGH, LOW);
      delay(1500);
    }
    showMessage("MOUNT OK", "Proceeding...");
    setLED(LOW, LOW, LOW);
    delay(800);
    currentState = (calibrationTimestamp > 0) ? MONITORING : BASELINE_CHECK;
  } else if (pressureOK || vibrationOK) {
    showMessage("Mount marginal", "Reposition for accuracy");
    setLED(LOW, HIGH, LOW);
    delay(1200);
    currentState = BASELINE_CHECK;
  } else {
    showMessage("POOR CONTACT", "Turn force pot up");
    setLED(LOW, LOW, HIGH);
    delay(1000);
  }
}

bool fingerprintMatches(float* f) {
  float dist = 0;
  for (int i = 0; i < NUM_FEATURES; i++) dist += fabs(f[i] - mountFingerprint[i]);
  return dist < 5.0;
}

void runBaselineHealthCheck() {
  showMessage("Checking machine", "health pattern...");
  float f[NUM_FEATURES];
  extractFeatures(f);
  bool looksHealthy = (f[1] < 4.0) && (f[2] < 5.0);
  if (!looksHealthy) {
    showMessage("Unusual pattern", "May pre-exist!");
    bot.sendMessage(CHAT_ID,
      "Heads up: first readings don't fully match a typical healthy pattern. "
      "May already have a developing issue. Calibrating cautiously - recommend inspection.", "");
    delay(1500);
  }
  currentState = CALIBRATING;
}

void runCalibration() {
  showMessage("Calibrating...", "Keep pot steady");
  const int SAMPLES = 20; // fewer samples in sim so it's not slow to test
  float sum[NUM_FEATURES] = {0}, sumSq[NUM_FEATURES] = {0};
  for (int s = 0; s < SAMPLES; s++) {
    float f[NUM_FEATURES];
    extractFeatures(f);
    for (int i = 0; i < NUM_FEATURES; i++) { sum[i] += f[i]; sumSq[i] += f[i] * f[i]; }
    delay(100);
  }
  for (int i = 0; i < NUM_FEATURES; i++) {
    featMean[i] = sum[i] / SAMPLES;
    featStd[i]  = sqrt(max(0.0f, sumSq[i] / SAMPLES - featMean[i] * featMean[i])) + 0.01f;
    mountFingerprint[i] = featMean[i];
    longTermAvg[i] = featMean[i];
  }
  longTermInit = true;
  calibrationTimestamp = millis();
  showMessage("Calibration", "Complete!");
  bot.sendMessage(CHAT_ID, "SentinelEar calibrated. Entering Learning Mode before full alerts.", "");
  delay(1000);
  currentState = LEARNING_MODE;
}

void runLearningMode() {
  if (millis() - lastCheck < CHECK_INTERVAL) return;
  lastCheck = millis();
  float f[NUM_FEATURES];
  extractFeatures(f);
  float distance = computeDistance(f);
  updateLongTermAverage(f);
  bool timeUp = (millis() - calibrationTimestamp) > SIM_LEARNING_MODE_MS; // shortened for sim
  if (distance > 6.0) {
    showMessage("Severe reading", "even while learning!");
    bot.sendMessage(CHAT_ID, "Severe reading detected even during Learning Mode - recommend checking now.", "");
    setLED(LOW, LOW, HIGH);
    tone(BUZZER_PIN, 2000, 500);
  } else {
    showMessage("Learning Mode", "Building confidence");
    setLED(LOW, LOW, LOW);
  }
  if (timeUp) {
    showMessage("Learning done", "Full monitoring ON");
    bot.sendMessage(CHAT_ID, "Learning Mode complete - full monitoring is now active.", "");
    currentState = MONITORING;
  }
}

void runMonitoring() {
  if (millis() - lastCheck < CHECK_INTERVAL) return;
  lastCheck = millis();
  int forceVal = analogRead(FORCE_PIN);
  float f[NUM_FEATURES];
  extractFeatures(f);
  float vibQuality = 1.0 - min(fabs((f[1] / 3.0) - 1.0), 1.0);

  if (f[0] < 0.3 && f[3] < 200) {
    showMessage("Machine OFF", "Monitoring paused");
    machineWasOff = true;
    setLED(LOW, LOW, LOW);
    return;
  }
  if (machineWasOff) {
    machineWasOff = false;
    currentState = MOUNT_CHECK;
    return;
  }
  if (forceVal < 1200 || vibQuality < 0.4) {
    currentState = MOUNT_DEGRADED;
    showMessage("Contact degraded", "Check mounting!");
    bot.sendMessage(CHAT_ID, "Sensor may have shifted. Fault-checking paused until mount confirmed.", "");
    setLED(LOW, HIGH, LOW);
    return;
  }

  updateLongTermAverage(f);
  float distance = computeDistance(f);
  float confidence = 100.0 / (1.0 + distance);

  if (distance < 2.0) {
    currentState = MONITORING;
    showMessage("Status: Normal", "Conf: " + String((int)confidence) + "%");
    setLED(HIGH, LOW, LOW);
  } else if (distance < 4.0) {
    currentState = WARNING_STATE;
    String label = classifyFault(f);
    showMessage("WARNING", label);
    setLED(LOW, HIGH, LOW);
    tone(BUZZER_PIN, 1000, 200);
    String msg = "Early warning - confidence " + String((int)confidence) +
                 "%. Closest match: " + label + ". Recommend inspection.";
    bot.sendMessage(CHAT_ID, msg, "");
  } else {
    currentState = CRITICAL_STATE;
    String label = classifyFault(f);
    showMessage("CRITICAL!", label);
    setLED(LOW, LOW, HIGH);
    tone(BUZZER_PIN, 2000, 800);
    String msg = "CRITICAL - confidence " + String((int)confidence) +
                 "%. Closest match: " + label + ". Service recommended immediately.";
    bot.sendMessage(CHAT_ID, msg, "");
  }
}

float computeDistance(float* f) {
  float dist = 0;
  for (int i = 0; i < NUM_FEATURES; i++) {
    float z = (f[i] - featMean[i]) / featStd[i];
    dist += fabs(z);
  }
  return dist / NUM_FEATURES;
}

void updateLongTermAverage(float* f) {
  if (!longTermInit) return;
  const float alpha = 0.001;
  for (int i = 0; i < NUM_FEATURES; i++) {
    longTermAvg[i] = (1 - alpha) * longTermAvg[i] + alpha * f[i];
  }
  for (int i = 0; i < NUM_FEATURES; i++) {
    featMean[i] = 0.999 * featMean[i] + 0.001 * longTermAvg[i];
  }
}

String classifyFault(float* f) {
  if (refCount == 0) return "Unclassified pattern";
  float best = 1e9, second = 1e9;
  String bestLabel = "Unclassified pattern";
  for (int i = 0; i < refCount; i++) {
    float d = 0;
    for (int j = 0; j < NUM_FEATURES; j++) d += fabs(f[j] - refExamples[i].feat[j]);
    if (d < best) { second = best; best = d; bestLabel = refExamples[i].label; }
    else if (d < second) { second = d; }
  }
  if (best > 8.0) return "Unclassified pattern";
  if ((second - best) < 1.0) return "Complex pattern";
  return bestLabel;
}

void checkButton() {
  static unsigned long lastPress = 0;
  if (digitalRead(BUTTON_PIN) == LOW && millis() - lastPress > 1000) {
    lastPress = millis();
    showMessage("Recalibrate?", "Confirm mount OK");
    delay(1500);
    refCount = 0;
    currentState = MOUNT_CHECK;
  }
}

void connectWiFi() {
  secured_client.setInsecure();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  showMessage("Connecting", "to WiFi...");
  while (WiFi.status() != WL_CONNECTED) delay(300);
  Serial.println("WiFi connected: " + WiFi.localIP().toString());
}

void showMessage(String line1, String line2) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(line1);
  display.setCursor(0, 12);
  display.println(line2);
  display.display();
  Serial.println(line1 + " | " + line2);
}

void setLED(int g, int y, int r) {
  digitalWrite(LED_GREEN, g);
  digitalWrite(LED_YELLOW, y);
  digitalWrite(LED_RED, r);
}
