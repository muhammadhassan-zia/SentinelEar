// ============================================================
// SentinelEar - COMPLETE INTEGRATED EDGE-AI FIRMWARE
// + SELF-LEARNING AI LAYER (per Ultimate Guide Feature 5)
//
// Self-learning additions in this version:
//   1. Telegram confirm/deny inline-keyboard feedback loop
//   2. Bounded k-NN reference set growth from CONFIRMED feedback only
//      (small, bounded influence - one bad tap can't corrupt the model)
//   3. Unclassified-fault naming flow - user can teach a new fault name
//      the first time an "Unclassified pattern" is confirmed
//   4. Honest "user-reported accuracy" tracking (/accuracy command)
//   5. Full model persistence (NVS/Preferences) - learned baseline,
//      reference examples, and accuracy stats all survive reboot/power loss
//   6. BUGFIX: Recalibrate button now actually forces a fresh calibration
//      (previously calibrationTimestamp was never cleared, so it silently
//      skipped straight back to Monitoring on the old baseline)
//
// Feature Set: 8 Core Edge-AI Capabilities
// Stability Updates: Multi-Sample ADC, EMA Smoothing & Paced Display
// Hardware: ESP32 + INMP441 + MPU6050 + OLED I2C + FSR + LEDs + Buzzer + Telegram
// ============================================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <arduinoFFT.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include <ESP_I2S.h>
#include <Preferences.h>
#include <math.h>

// ---------- USER CONFIGURATION ----------
const char* WIFI_SSID     = "YOUR_WIFI_SSID";
const char* WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";
const char* BOT_TOKEN     = "YOUR_BOT_TOKEN";
const char* CHAT_ID       = "YOUR_CHAT_ID";
float MOTOR_SPEED_HZ      = 50.0; // Operating frequency of monitored motor (Hz)
// ----------------------------------------

// ---------- PACING & SAMPLING CONFIGURATION ----------
const unsigned long OLED_REFRESH_INTERVAL  = 1000; // Update display every 1000 ms (1 second)
const unsigned long SENSOR_SAMPLE_INTERVAL = 150;  // Read sensors every 150 ms
const unsigned long CHECK_INTERVAL         = 3000; // State machine evaluation every 3 sec
const unsigned long FEEDBACK_POLL_INTERVAL = 4000;  // Poll Telegram for confirm/deny replies
const unsigned long FEEDBACK_TIMEOUT_MS    = (15UL * 60UL * 1000UL); // Drop stale pending feedback after 15 min
// -----------------------------------------------------

// ---------- HARDWARE PIN MAPPING ----------
#define FORCE_PIN         34   // FSR Analog Input (Leg 2 + 10k pull-down + 103 Capacitor)
#define BUTTON_PIN        27   // Recalibration Pushbutton (Internal Pullup)
#define LED_GREEN         4    // Green Status LED
#define LED_YELLOW        16   // Yellow Status LED
#define LED_RED           17   // Red Status LED
#define BUZZER_PIN        26   // Alert Buzzer

#define I2S_WS            15   // INMP441 WS (LRCL)
#define I2S_SCK           14   // INMP441 SCK (BCLK)
#define I2S_SD            32   // INMP441 SD (DOUT)
// ------------------------------------------

#define SAMPLE_RATE       16000
#define FFT_SAMPLES       512
#define NUM_FEATURES      5    // [vibRMS, crestFactor, kurtosis, audioLevel, freqRatio]
#define MAX_REF_EXAMPLES  15   // Bounded k-NN reference buffer size
#define LEARNING_MODE_MS  (48UL * 60UL * 60UL * 1000UL) // 48 Hours in milliseconds
#define MPU_ADDR          0x68
#define MAX_LABEL_LEN      24

#define SCREEN_WIDTH      128
#define SCREEN_HEIGHT     64
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

I2SClass I2S_mic;
WiFiClientSecure secured_client;
UniversalTelegramBot bot(BOT_TOKEN, secured_client);
Preferences prefs;

// FFT Variables
double vReal[FFT_SAMPLES];
double vImag[FFT_SAMPLES];
ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, FFT_SAMPLES, SAMPLE_RATE);

// SentinelEar System States
enum State { 
  MOUNT_CHECK, BASELINE_CHECK, CALIBRATING, LEARNING_MODE, 
  MONITORING, WARNING_STATE, CRITICAL_STATE, MOUNT_DEGRADED 
};
State currentState = MOUNT_CHECK;

// Live Sensor Telemetry Structure
struct LiveData {
  int forceRaw;
  float audioLevel;
  float peakFreq;
  float ax, ay, az;
  float pitch, roll;
  float accelMag;
  float vibRms;
  float crestFactor;
  float kurtosis;
  float freqRatio;
};
LiveData live;

// Model Feature Data
float featMean[NUM_FEATURES];
float featStd[NUM_FEATURES];
float mountFingerprint[NUM_FEATURES];
float longTermAvg[NUM_FEATURES];
bool longTermInit = false;

// Bounded k-NN Reference Structure
struct RefExample { 
  float feat[NUM_FEATURES]; 
  String label; 
};
RefExample refExamples[MAX_REF_EXAMPLES];
int refCount = 0;

// ---------- SELF-LEARNING FEEDBACK STATE ----------
bool feedbackPending = false;      // waiting on a Confirm/Deny tap
bool awaitingLabelText = false;    // waiting on a typed fault name (unclassified case)
float pendingFeatures[NUM_FEATURES];
String pendingLabel = "";
String pendingSeverity = "";
unsigned long feedbackTimestamp = 0;
unsigned long lastFeedbackPoll = 0;
State lastAlertedState = MOUNT_CHECK; // used to edge-trigger alerts, not spam every cycle
uint32_t confirmedCount = 0;
uint32_t deniedCount = 0;
// ---------------------------------------------------

// System Timers
unsigned long calibrationTimestamp = 0;
unsigned long lastCheck = 0;
unsigned long lastOledRefresh = 0;
unsigned long lastSensorSample = 0;
bool machineWasOff = false;

// Function Declarations
void updateLiveSensors();
void extractFeatures(float* out);
void renderRealtimeDashboard();
void showStatusText(String line1, String line2);
void i2cBusRecovery();
bool mpuInit();
bool mpuReadAccelGyro(float &ax, float &ay, float &az, float &gx, float &gy, float &gz);
void i2sInit();
void readMicFFT(float &audioLevel, float &peakFreq);
void setLED(int g, int y, int r);
void connectWiFi();
void checkButton();
float computeDistance(float* f);
void updateLongTermAverage(float* f);
bool fingerprintMatches(float* f);
String classifyFault(float* f);
void addConfirmedExample(float* f, String label);

void runMountCheck();
void runBaselineHealthCheck();
void runCalibration();
void runLearningMode();
void runMonitoring();

// Self-learning AI functions
void saveModelToNVS();
void loadModelFromNVS();
void resetLearnedModel();
void sendFaultAlert(String severity, String label, int confidence, float* f);
void checkTelegramFeedback();
void sendAccuracyReport(String chatId);

// ==========================================
// PACED REAL-TIME OLED DASHBOARD
// ==========================================
void renderRealtimeDashboard() {
  display.clearDisplay();

  // Header Bar: Current System State
  display.fillRect(0, 0, SCREEN_WIDTH, 11, SSD1306_WHITE);
  display.setTextColor(SSD1306_BLACK, SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(2, 2);

  switch (currentState) {
    case MOUNT_CHECK:     display.print("MOUNT CHECK"); break;
    case BASELINE_CHECK:  display.print("BASELINE CHK"); break;
    case CALIBRATING:     display.print("CALIBRATING"); break;
    case LEARNING_MODE:   display.print("LEARNING (48h)"); break;
    case MONITORING:      display.print("MONITORING"); break;
    case WARNING_STATE:   display.print("WARNING!"); break;
    case CRITICAL_STATE:  display.print("CRITICAL!"); break;
    case MOUNT_DEGRADED:  display.print("MOUNT DEGRAD"); break;
  }
  display.setTextColor(SSD1306_WHITE);

  // Line 1: Live FSR Pressure & Audio RMS
  display.setCursor(0, 13);
  display.print("FSR: "); display.print(live.forceRaw);
  display.setCursor(68, 13);
  display.print("MIC: "); display.print((int)live.audioLevel);

  // Line 2: Real-time MPU6050 Tilt (Pitch & Roll Angles)
  display.setCursor(0, 24);
  display.print("PITCH:"); display.print((int)live.pitch); display.print((char)247);
  display.setCursor(68, 24);
  display.print("ROLL:"); display.print((int)live.roll); display.print((char)247);

  // Line 3: Vibration RMS & FFT Frequency Ratio
  display.setCursor(0, 35);
  display.print("VIB:"); display.print(live.vibRms, 2); display.print("g");
  display.setCursor(68, 35);
  display.print("RATIO:"); display.print(live.freqRatio, 1); display.print("x");

  // Line 4: Live Force Pressure Visual Gauge
  display.drawRect(0, 48, SCREEN_WIDTH, 16, SSD1306_WHITE);
  int barFill = map(constrain(live.forceRaw, 0, 4095), 0, 4095, 0, SCREEN_WIDTH - 4);
  display.fillRect(2, 50, barFill, 12, SSD1306_WHITE);

  display.display();
}

void showStatusText(String line1, String line2) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(2);
  display.setCursor(0, 5);
  display.println(line1);
  display.setTextSize(1);
  display.setCursor(0, 35);
  display.println(line2);
  display.display();
}

// ==========================================
// SMOOTHED SENSOR SAMPLING ENGINE
// ==========================================
void updateLiveSensors() {
  if (millis() - lastSensorSample < SENSOR_SAMPLE_INTERVAL) return;
  lastSensorSample = millis();

  // 1. Multi-Sample FSR Pressure (Averages 16 reads to eliminate ESP32 ADC noise)
  long forceSum = 0;
  for (int i = 0; i < 16; i++) {
    forceSum += analogRead(FORCE_PIN);
  }
  int rawForceAvg = forceSum / 16;
  
  // Apply Exponential Moving Average (EMA) smoothing to FSR reading
  if (live.forceRaw == 0) live.forceRaw = rawForceAvg;
  else live.forceRaw = (int)(0.80 * live.forceRaw + 0.20 * rawForceAvg);

  // 2. Read MPU6050 Motion & Orientation
  float ax = 0, ay = 0, az = 0, gx = 0, gy = 0, gz = 0;
  if (mpuReadAccelGyro(ax, ay, az, gx, gy, gz)) {
    live.ax = ax; live.ay = ay; live.az = az;
    float currentMag = sqrt(ax * ax + ay * ay + az * az);
    live.accelMag = 0.85 * live.accelMag + 0.15 * currentMag;

    // Calculate Pitch and Roll angles with low-pass filter
    float rawPitch = atan2(-ax, sqrt(ay * ay + az * az)) * 57.2958;
    float rawRoll  = atan2(ay, az) * 57.2958;

    live.pitch = 0.85 * live.pitch + 0.15 * rawPitch;
    live.roll  = 0.85 * live.roll  + 0.15 * rawRoll;
  }

  // 3. Vibration RMS & Crest Factor Smoothing
  float dynamicVib = fabs(live.accelMag - 9.80665);
  live.vibRms = 0.85 * live.vibRms + 0.15 * dynamicVib;
  
  float targetCrest = (live.vibRms > 0.05) ? (live.accelMag / live.vibRms) : 1.0;
  live.crestFactor = 0.85 * live.crestFactor + 0.15 * targetCrest;
  live.kurtosis = 3.0; // Statistical baseline default

  // 4. Sample Microphone and Smooth Audio Level
  float rawAudio = 0, rawFreq = 0;
  readMicFFT(rawAudio, rawFreq);
  
  live.audioLevel = 0.80 * live.audioLevel + 0.20 * rawAudio;
  live.peakFreq   = 0.80 * live.peakFreq   + 0.20 * rawFreq;
  live.freqRatio  = (MOTOR_SPEED_HZ > 0) ? (live.peakFreq / MOTOR_SPEED_HZ) : 0;
}

void extractFeatures(float* out) {
  out[0] = live.vibRms;
  out[1] = live.crestFactor;
  out[2] = live.kurtosis;
  out[3] = live.audioLevel;
  out[4] = live.freqRatio;
}

// ==========================================
// HARDWARE DRIVERS & I2C/I2S BUS RECOVERY
// ==========================================
void i2cBusRecovery() {
  Wire.end();
  pinMode(22, OUTPUT); 
  pinMode(21, INPUT_PULLUP); 
  for (int i = 0; i < 9; i++) {
    digitalWrite(22, HIGH); delayMicroseconds(5);
    digitalWrite(22, LOW); delayMicroseconds(5);
  }
  pinMode(22, INPUT);
  Wire.begin(21, 22);
  Wire.setTimeOut(1000);
}

bool mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B); 
  Wire.write(0);    
  return Wire.endTransmission() == 0;
}

bool mpuReadAccelGyro(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); 
  if (Wire.endTransmission(false) != 0) {
    i2cBusRecovery();
    return false;
  }
  if (Wire.requestFrom(MPU_ADDR, 14, true) < 14) {
    i2cBusRecovery();
    return false;
  }
  int16_t rawAx = Wire.read() << 8 | Wire.read();
  int16_t rawAy = Wire.read() << 8 | Wire.read();
  int16_t rawAz = Wire.read() << 8 | Wire.read();
  Wire.read(); Wire.read(); 
  int16_t rawGx = Wire.read() << 8 | Wire.read();
  int16_t rawGy = Wire.read() << 8 | Wire.read();
  int16_t rawGz = Wire.read() << 8 | Wire.read();
  
  ax = (rawAx / 16384.0) * 9.80665;
  ay = (rawAy / 16384.0) * 9.80665;
  az = (rawAz / 16384.0) * 9.80665;
  gx = rawGx / 131.0; gy = rawGy / 131.0; gz = rawGz / 131.0;
  return true;
}

void i2sInit() {
  I2S_mic.setPins(I2S_SCK, I2S_WS, -1, I2S_SD);
  if (!I2S_mic.begin(I2S_MODE_STD, SAMPLE_RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO)) {
    Serial.println(F("[FAIL] INMP441 Mic Initialization Failed"));
  }
}

void readMicFFT(float &audioLevel, float &peakFreq) {
  int32_t buffer[FFT_SAMPLES];
  size_t bytesRead = 0;
  
  int availableBytes = I2S_mic.available();
  if (availableBytes > 0) {
    size_t toRead = min((size_t)availableBytes, sizeof(buffer));
    bytesRead = I2S_mic.readBytes((char*)buffer, toRead);
  }
  
  int samplesRead = bytesRead / sizeof(int32_t);
  if (samplesRead <= 0) {
    audioLevel = 0; peakFreq = 0;
    return;
  }

  double sumSq = 0;
  for (int i = 0; i < FFT_SAMPLES; i++) {
    if (i < samplesRead) {
      int32_t sample = buffer[i] >> 14;
      vReal[i] = (double)sample;
      sumSq += (double)sample * (double)sample;
    } else {
      vReal[i] = 0;
    }
    vImag[i] = 0.0;
  }

  audioLevel = sqrt(sumSq / samplesRead);

  // Compute Fast Fourier Transform
  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();
  peakFreq = FFT.majorPeak();
}

void setLED(int g, int y, int r) {
  digitalWrite(LED_GREEN, g);
  digitalWrite(LED_YELLOW, y);
  digitalWrite(LED_RED, r);
}

void connectWiFi() {
  if (String(WIFI_SSID) == "YOUR_WIFI_SSID") {
    Serial.println(F("[INFO] WiFi setup skipped (Default SSID)"));
    WiFi.mode(WIFI_OFF);
    return;
  }
  secured_client.setInsecure();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  showStatusText("WiFi", "Connecting...");
  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED) {
    delay(300);
    if (millis() - start > 10000) {
      Serial.println(F("[WARN] WiFi timeout. Offline operation active."));
      WiFi.disconnect(true);
      WiFi.mode(WIFI_OFF);
      return;
    }
  }
  Serial.println(F("[OK] WiFi Connected"));
}

// ==========================================
// SELF-LEARNING AI LAYER
// ==========================================

// Adds a confirmed reading to the bounded k-NN reference set.
// Round-robin overwrite once full - keeps the model's memory small
// and bounded, so a single bad confirmation can't dominate future matches.
void addConfirmedExample(float* f, String label) {
  int slot = refCount < MAX_REF_EXAMPLES ? refCount++ : (int)(millis() % MAX_REF_EXAMPLES);
  for (int i = 0; i < NUM_FEATURES; i++) refExamples[slot].feat[i] = f[i];
  refExamples[slot].label = label;
}

// Persist the learned baseline, reference set, and accuracy stats to flash.
// Called only on meaningful events (not every loop) to limit flash wear.
void saveModelToNVS() {
  prefs.begin("sentinel", false);
  prefs.putULong("calibTs", calibrationTimestamp);
  prefs.putBytes("featMean", featMean, sizeof(featMean));
  prefs.putBytes("featStd", featStd, sizeof(featStd));
  prefs.putBytes("mountFp", mountFingerprint, sizeof(mountFingerprint));
  prefs.putBytes("longAvg", longTermAvg, sizeof(longTermAvg));
  prefs.putInt("refCount", refCount);
  for (int i = 0; i < refCount; i++) {
    prefs.putBytes(("rf" + String(i)).c_str(), refExamples[i].feat, sizeof(refExamples[i].feat));
    prefs.putString(("rl" + String(i)).c_str(), refExamples[i].label);
  }
  prefs.putUInt("confirmed", confirmedCount);
  prefs.putUInt("denied", deniedCount);
  prefs.end();
  Serial.println(F("[NVS] Model saved."));
}

// Restore a previously learned model on boot, so learning survives
// power loss/reboot instead of starting from zero every time.
void loadModelFromNVS() {
  prefs.begin("sentinel", true);
  calibrationTimestamp = prefs.getULong("calibTs", 0);
  if (calibrationTimestamp > 0) {
    prefs.getBytes("featMean", featMean, sizeof(featMean));
    prefs.getBytes("featStd", featStd, sizeof(featStd));
    prefs.getBytes("mountFp", mountFingerprint, sizeof(mountFingerprint));
    prefs.getBytes("longAvg", longTermAvg, sizeof(longTermAvg));
    longTermInit = true;

    refCount = prefs.getInt("refCount", 0);
    if (refCount > MAX_REF_EXAMPLES) refCount = MAX_REF_EXAMPLES;
    for (int i = 0; i < refCount; i++) {
      prefs.getBytes(("rf" + String(i)).c_str(), refExamples[i].feat, sizeof(refExamples[i].feat));
      refExamples[i].label = prefs.getString(("rl" + String(i)).c_str(), "Unclassified pattern");
    }
    confirmedCount = prefs.getUInt("confirmed", 0);
    deniedCount = prefs.getUInt("denied", 0);
    Serial.println("[NVS] Restored learned model: " + String(refCount) +
                    " reference fault(s), " + String(confirmedCount) + " confirmed / " +
                    String(deniedCount) + " denied historically.");
  } else {
    Serial.println(F("[NVS] No saved model found - fresh calibration required."));
  }
  prefs.end();
}

// Wipes the learned model (used by button recalibration and /reset command).
void resetLearnedModel() {
  calibrationTimestamp = 0;
  longTermInit = false;
  refCount = 0;
  feedbackPending = false;
  awaitingLabelText = false;
  prefs.begin("sentinel", false);
  prefs.clear();
  prefs.end();
}

// Sends a fault alert. On a fresh transition into WARNING/CRITICAL, attaches
// a Confirm/Deny inline keyboard so the user can teach the model whether this
// reading was a real fault - this is the core self-learning feedback loop.
void sendFaultAlert(String severity, String label, int confidence, float* f) {
  String text = severity + ": Confidence " + String(confidence) +
                "%. Closest match: " + label + ".";

  if (WiFi.status() != WL_CONNECTED) return;

  if (!feedbackPending) {
    for (int i = 0; i < NUM_FEATURES; i++) pendingFeatures[i] = f[i];
    pendingLabel = label;
    pendingSeverity = severity;
    feedbackPending = true;
    feedbackTimestamp = millis();

    String keyboardJson = "[[{ \"text\" : \"\\u2705 Confirm real fault\", \"callback_data\" : \"fb_confirm\" },"
                           "{ \"text\" : \"\\u274C Not a fault\", \"callback_data\" : \"fb_deny\" }]]";
    bot.sendMessageWithInlineKeyboard(CHAT_ID, text + " Is this a real fault?", "", keyboardJson);
  } else {
    // A feedback request is already awaiting a reply - don't stack keyboards, just log.
    bot.sendMessage(CHAT_ID, text, "");
  }
}

void sendAccuracyReport(String chatId) {
  uint32_t total = confirmedCount + deniedCount;
  String msg;
  if (total == 0) {
    msg = "No confirmed or denied alerts yet. User-reported accuracy will show here once you respond to a few alerts.";
  } else {
    int pct = (int)((confirmedCount * 100UL) / total);
    msg = "User-reported accuracy: " + String(pct) + "% (" + String(confirmedCount) +
          " confirmed, " + String(deniedCount) + " denied out of " + String(total) +
          " total responses). Note: this reflects what YOU reported, not independently verified accuracy.";
  }
  bot.sendMessage(chatId, msg, "");
}

// Polls Telegram for Confirm/Deny taps or typed fault-name replies.
// Non-blocking-ish: called on a timer from loop(), not every cycle.
void checkTelegramFeedback() {
  if (millis() - lastFeedbackPoll < FEEDBACK_POLL_INTERVAL) return;
  lastFeedbackPoll = millis();
  if (WiFi.status() != WL_CONNECTED) return;

  // Drop stale pending feedback so the system doesn't wait forever
  if (feedbackPending && (millis() - feedbackTimestamp > FEEDBACK_TIMEOUT_MS)) {
    feedbackPending = false;
    awaitingLabelText = false;
  }

  int numNewMessages = bot.getUpdates(bot.last_message_received + 1);
  while (numNewMessages) {
    for (int i = 0; i < numNewMessages; i++) {
      String chatId = bot.messages[i].chat_id;
      String text = bot.messages[i].text;

      if (bot.messages[i].type == "callback_query") {
        if (text == "fb_confirm" && feedbackPending) {
          confirmedCount++;
          if (pendingLabel != "Unclassified pattern" && pendingLabel != "Complex pattern") {
            // Already has a known label from k-NN match - reinforce it directly.
            addConfirmedExample(pendingFeatures, pendingLabel);
            feedbackPending = false;
            bot.sendMessage(chatId, "Confirmed - thanks. This pattern is now reinforced in the model.", "");
            saveModelToNVS();
          } else {
            // No good label yet - ask the user to teach one.
            awaitingLabelText = true;
            bot.sendMessage(chatId, "Thanks for confirming! What should I call this fault? Reply with a short name (e.g. \"Bearing wear\").", "");
          }
        } else if (text == "fb_deny" && feedbackPending) {
          deniedCount++;
          feedbackPending = false;
          awaitingLabelText = false;
          bot.sendMessage(chatId, "Got it - marked as not a real fault. It will not be added to the model.", "");
          saveModelToNVS();
        }
        bot.answerCallbackQuery(bot.messages[i].query_id, "Thanks!");
      } else if (bot.messages[i].type == "message") {
        if (awaitingLabelText) {
          String label = text;
          label.trim();
          if (label.length() > MAX_LABEL_LEN) label = label.substring(0, MAX_LABEL_LEN);
          if (label.length() > 0) {
            addConfirmedExample(pendingFeatures, label);
            awaitingLabelText = false;
            feedbackPending = false;
            bot.sendMessage(chatId, "Got it - logged as \"" + label + "\". SentinelEar will recognize this pattern next time.", "");
            saveModelToNVS();
          }
        } else if (text == "/accuracy") {
          sendAccuracyReport(chatId);
        } else if (text == "/reset") {
          resetLearnedModel();
          currentState = MOUNT_CHECK;
          bot.sendMessage(chatId, "Learned model wiped. Recalibration will begin on next Mount Check.", "");
        }
      }
    }
    numNewMessages = bot.getUpdates(bot.last_message_received + 1);
  }
}

// ==========================================
// SETUP AND MAIN EXECUTION LOOP
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println(F("\n=== SentinelEar Firmware Initialized ==="));

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_YELLOW, OUTPUT);
  pinMode(LED_RED, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);

  setLED(HIGH, HIGH, HIGH);
  tone(BUZZER_PIN, 1500, 200);
  delay(300);
  setLED(LOW, LOW, LOW);

  Wire.begin(21, 22);
  Wire.setTimeOut(1000);
  Wire.setClock(100000);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("[FAIL] OLED Display 0x3C unreachable"));
  } else {
    display.clearDisplay();
    display.display();
  }

  if (!mpuInit()) {
    Serial.println(F("[FAIL] MPU6050 unreachable"));
    showStatusText("MPU FAIL", "Check Bus");
    while (1) {
      setLED(LOW, LOW, HIGH); delay(200);
      setLED(LOW, LOW, LOW);  delay(200);
    }
  }

  i2sInit();
  connectWiFi();

  // Restore any previously learned model (baseline + reference set + accuracy)
  loadModelFromNVS();

  showStatusText("SENTINEL", "READY");
  delay(1000);
  currentState = MOUNT_CHECK;
}

void loop() {
  // 1. High-frequency filtered telemetry update
  updateLiveSensors();

  // 2. Refresh OLED (~1 FPS paced display render)
  if (millis() - lastOledRefresh >= OLED_REFRESH_INTERVAL) {
    lastOledRefresh = millis();
    renderRealtimeDashboard();
  }

  // 3. Evaluate Edge-AI State Machine
  switch (currentState) {
    case MOUNT_CHECK:     runMountCheck();          break;
    case BASELINE_CHECK:  runBaselineHealthCheck();  break;
    case CALIBRATING:     runCalibration();          break;
    case LEARNING_MODE:   runLearningMode();         break;
    case MONITORING:      runMonitoring();           break;
    case WARNING_STATE:   runMonitoring();           break;
    case CRITICAL_STATE:  runMonitoring();           break;
    case MOUNT_DEGRADED:  runMountCheck();           break;
  }

  checkButton();

  // 4. Poll for Confirm/Deny feedback + /accuracy /reset commands
  checkTelegramFeedback();
}

// ==========================================
// SENTINELEAR STATE MACHINE FUNCTIONS
// ==========================================
void runMountCheck() {
  float f[NUM_FEATURES];
  extractFeatures(f);
  
  float vibQuality = 1.0 - min(fabs((f[1] / 3.0) - 1.0), 1.0);
  bool pressureOK = live.forceRaw > 1200;
  bool vibrationOK = vibQuality > 0.5;

  if (pressureOK && vibrationOK) {
    if (calibrationTimestamp > 0 && !fingerprintMatches(f)) {
      showStatusText("MOUNT MOVED", "Recalibrate Recommended");
      bot.sendMessage(CHAT_ID, "Mount position shifted since calibration. Recalibration recommended.", "");
      setLED(LOW, HIGH, LOW);
      delay(1500);
    }
    setLED(LOW, LOW, LOW);
    if (millis() - lastCheck > 1200) {
      lastCheck = millis();
      currentState = (calibrationTimestamp > 0) ? MONITORING : BASELINE_CHECK;
    }
  } else {
    setLED(LOW, HIGH, LOW);
  }
}

bool fingerprintMatches(float* f) {
  float dist = 0;
  for (int i = 0; i < NUM_FEATURES; i++) dist += fabs(f[i] - mountFingerprint[i]);
  return dist < 5.0;
}

void runBaselineHealthCheck() {
  showStatusText("HEALTH CHK", "Analyzing...");
  float f[NUM_FEATURES];
  extractFeatures(f);

  bool looksHealthy = (f[1] < 4.0) && (f[2] < 5.0);

  if (!looksHealthy) {
    showStatusText("UNUSUAL PATTERN", "Pre-existing fault?");
    bot.sendMessage(CHAT_ID, "Warning: Day-1 readings deviate from normal periodic signal. Pre-existing issue suspected.", "");
    delay(1500);
  }
  currentState = CALIBRATING;
}

void runCalibration() {
  showStatusText("CALIBRATING", "Hold Machine Steady");
  const int SAMPLES = 30;
  float sum[NUM_FEATURES] = {0}, sumSq[NUM_FEATURES] = {0};

  for (int s = 0; s < SAMPLES; s++) {
    updateLiveSensors();
    float f[NUM_FEATURES];
    extractFeatures(f);
    for (int i = 0; i < NUM_FEATURES; i++) {
      sum[i] += f[i];
      sumSq[i] += f[i] * f[i];
    }
    delay(60);
  }

  for (int i = 0; i < NUM_FEATURES; i++) {
    featMean[i] = sum[i] / SAMPLES;
    featStd[i]  = sqrt(max(0.0f, sumSq[i] / SAMPLES - featMean[i] * featMean[i])) + 0.01f;
    mountFingerprint[i] = featMean[i];
    longTermAvg[i] = featMean[i];
  }
  longTermInit = true;
  calibrationTimestamp = millis();

  showStatusText("CALIBRATION", "Complete");
  bot.sendMessage(CHAT_ID, "SentinelEar calibrated. Entering 48-Hour Learning Mode.", "");
  delay(1000);
  currentState = LEARNING_MODE;

  // Persist the fresh baseline immediately so a reboot mid-Learning-Mode
  // doesn't lose the calibration that was just captured.
  saveModelToNVS();
}

void runLearningMode() {
  if (millis() - lastCheck < CHECK_INTERVAL) return;
  lastCheck = millis();

  float f[NUM_FEATURES];
  extractFeatures(f);
  float distance = computeDistance(f);
  updateLongTermAverage(f);

  bool timeUp = (millis() - calibrationTimestamp) > LEARNING_MODE_MS;

  if (distance > 6.0) {
    setLED(LOW, LOW, HIGH);
    tone(BUZZER_PIN, 2000, 300);
    bot.sendMessage(CHAT_ID, "Severe anomaly detected during Learning Mode!", "");
  } else {
    setLED(LOW, LOW, LOW);
  }

  if (timeUp) {
    bot.sendMessage(CHAT_ID, "48-Hour Learning Mode complete. Full monitoring engaged.", "");
    currentState = MONITORING;
  }
}

void runMonitoring() {
  if (millis() - lastCheck < CHECK_INTERVAL) return;
  lastCheck = millis();

  float f[NUM_FEATURES];
  extractFeatures(f);

  // Machine OFF / Idle Detection
  if (f[0] < 0.2 && f[3] < 150) {
    machineWasOff = true;
    setLED(LOW, LOW, LOW);
    return;
  }

  // Automatic Machine Resume
  if (machineWasOff) {
    machineWasOff = false;
    currentState = MOUNT_CHECK;
    return;
  }

  // Live Contact Loss Recovery (Triggers instantly without needing a reboot)
  if (live.forceRaw < 1200) {
    currentState = MOUNT_DEGRADED;
    setLED(LOW, HIGH, LOW);
    bot.sendMessage(CHAT_ID, "Alert: Mount contact degraded or detached! Monitoring paused.", "");
    return;
  }

  // Environmental Drift Adaptation & Distance Evaluation
  updateLongTermAverage(f);
  float distance = computeDistance(f);
  int confidence = (int)(100.0 / (1.0 + distance));

  State previousState = currentState;

  if (distance < 2.0) {
    currentState = MONITORING;
    setLED(HIGH, LOW, LOW);
  } else if (distance < 4.0) {
    currentState = WARNING_STATE;
    setLED(LOW, HIGH, LOW);
    tone(BUZZER_PIN, 1000, 200);
  } else {
    currentState = CRITICAL_STATE;
    setLED(LOW, LOW, HIGH);
    tone(BUZZER_PIN, 2000, 600);
  }

  // Only request feedback on a fresh transition into Warning/Critical -
  // stays quiet while the same fault persists across checks (per guide's
  // "Ongoing -> No action, Calmer" behavior), and never re-triggers a
  // Confirm/Deny keyboard while one is already awaiting a reply.
  if (currentState != previousState &&
      (currentState == WARNING_STATE || currentState == CRITICAL_STATE)) {
    String label = classifyFault(f);
    String severity = (currentState == CRITICAL_STATE) ? "CRITICAL" : "WARNING";
    sendFaultAlert(severity, label, confidence, f);
  }
  lastAlertedState = currentState;
}

// Distance Metric Computation
float computeDistance(float* f) {
  float dist = 0;
  for (int i = 0; i < NUM_FEATURES; i++) {
    float z = (f[i] - featMean[i]) / featStd[i];
    if (!isnan(z)) dist += fabs(z);
  }
  return dist / NUM_FEATURES;
}

// Environmental Drift Moving Average Adaptation
void updateLongTermAverage(float* f) {
  if (!longTermInit) return;
  const float alpha = 0.001;
  for (int i = 0; i < NUM_FEATURES; i++) {
    longTermAvg[i] = (1 - alpha) * longTermAvg[i] + alpha * f[i];
    featMean[i] = 0.999 * featMean[i] + 0.001 * longTermAvg[i];
  }
}

// Fault Naming via Bounded k-NN
String classifyFault(float* f) {
  if (refCount == 0) return "Unclassified pattern";

  float best = 1e9, second = 1e9;
  String bestLabel = "Unclassified pattern";

  for (int i = 0; i < refCount; i++) {
    float d = 0;
    for (int j = 0; j < NUM_FEATURES; j++) d += fabs(f[j] - refExamples[i].feat[j]);
    if (d < best) { 
      second = best; 
      best = d; 
      bestLabel = refExamples[i].label; 
    } else if (d < second) { 
      second = d; 
    }
  }

  if (best > 8.0) return "Unclassified pattern";
  if ((second - best) < 1.0) return "Complex pattern";
  return bestLabel;
}

// Pushbutton Handler
void checkButton() {
  static unsigned long lastPress = 0;
  if (digitalRead(BUTTON_PIN) == LOW && millis() - lastPress > 1000) {
    lastPress = millis();
    showStatusText("RECALIBRATE", "Resetting Model...");
    delay(800);
    // BUGFIX: previously only refCount was cleared, leaving calibrationTimestamp
    // set - runMountCheck would then skip straight back to MONITORING on the
    // OLD baseline instead of actually recalibrating. resetLearnedModel()
    // clears everything (baseline + reference set) so a fresh calibration
    // genuinely happens next.
    resetLearnedModel();
    currentState = MOUNT_CHECK;
  }
}
