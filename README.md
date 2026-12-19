# SentinelEar
Low-cost ESP32 predictive machine-health monitor using DSP (FFT, Crest Factor, Kurtosis), bounded k-NN fault naming, and a self-learning Telegram feedback loop.
# SentinelEar

![Platform](https://img.shields.io/badge/Platform-ESP32-00979D)
![Language](https://img.shields.io/badge/Firmware-Arduino%20C%2B%2B-00979D)
![Validation](https://img.shields.io/badge/DSP%20Validation-MATLAB-E16737)
![License](https://img.shields.io/badge/License-MIT-green)
[![Wokwi Simulation](https://img.shields.io/badge/Simulation-Try%20Live%20on%20Wokwi-brightgreen)](https://wokwi.com/projects/471788923265595393)

Low-cost ESP32 predictive machine-health monitor using DSP (FFT, Crest Factor, Kurtosis), bounded k-NN fault naming, and a self-learning Telegram feedback loop.

---

## Live Simulation

Test the circuit and fault logic directly in your browser without hardware: **[Open SentinelEar in Wokwi](https://wokwi.com/projects/471788923265595393)**

![SentinelEar Wokwi Simulation](docs/images/wokwi_simulation.png)

---

## Hardware Build

Built around an **ESP32** paired with an **MPU6050** vibration sensor, **INMP441** I2S microphone, **SSD1306** OLED display, status LEDs (`LED_YELLOW` on GPIO 19, `LED_RED` on GPIO 18), and **Telegram Bot API** notifications.

![SentinelEar Hardware Breadboard Build](docs/images/hardware.jpeg)

---

## Pre-Hardware DSP Validation (MATLAB)

Before full field testing, the firmware's feature-extraction math (**RMS**, **Crest Factor**, **Kurtosis**, and single-sided **FFT peak frequency**) was validated in MATLAB using a reproducible 16 kHz **synthetic 50 Hz motor model** (`rng(42)`) comparing smooth harmonic rotation against periodic ~12 Hz bearing-wear impacts.

### Waveform Comparison (Normal vs. Simulated Bearing Impacts)
![Synthetic 50 Hz Motor Waveform Comparison](docs/images/matlab_waveform_comparison.png)

### Feature Separation (Matches Firmware Metrics)
![SentinelEar MATLAB DSP Validation Bar Chart](docs/images/matlab_validation_plot.png)

| Feature | Normal (Simulated) | Bearing Fault (Simulated) | Observation |
| :--- | :---: | :---: | :--- |
| **Crest Factor** | ~2.75 | ~6.5 | Jumps well above the normal baseline |
| **Kurtosis** | ~2.0 | ~4.3 | More than doubles under impulsive bearing impacts |

*Note: Exact signal-generation and DSP code is available in [`matlab/sentinelear_validate_single.m`](matlab/sentinelear_validate_single.m). Values above reflect the plotted synthetic model output; swap in real sensor/MIMII recordings for field calibration.*

---

## Repository Structure

| Path | Description |
| :--- | :--- |
| [`firmware/SentinalEAR.ino`](firmware/SentinalEAR.ino) | Main ESP32 firmware (credentials removed; `LED_YELLOW` GPIO 19, `LED_RED` GPIO 18) |
| [`simulation/diagram.json`](simulation/diagram.json) | Wokwi circuit wiring definition |
| [`simulation/sketch.ino`](simulation/sketch.ino) | Wokwi simulation sketch |
| [`matlab/sentinelear_validate_single.m`](matlab/sentinelear_validate_single.m) | Standalone base-MATLAB DSP validation script (no paid toolboxes required) |
| [`docs/SentinelEar_Project_Report.pdf`](docs/SentinelEar_Project_Report.pdf) | Full project documentation and design report |
| [`docs/SentinelEar_PreHardware_Verification_Guide.pdf`](docs/SentinelEar_PreHardware_Verification_Guide.pdf) | Pre-hardware verification methodology and thresholds guide |
| `docs/images/` | Hardware photo, Wokwi schematic screenshot, and MATLAB validation plots |

---

## Quick Start

1. Open [`firmware/SentinalEAR.ino`](firmware/SentinalEAR.ino) in the Arduino IDE with ESP32 board support installed.
2. Add your own Wi-Fi SSID, Wi-Fi password, Telegram Bot Token, and Chat ID in the placeholder configuration section before flashing.
3. Verify indicator LED pin assignments match your wiring (`LED_YELLOW` = GPIO 19, `LED_RED` = GPIO 18).
4. To reproduce the DSP plots offline or in MATLAB Online, run [`matlab/sentinelear_validate_single.m`](matlab/sentinelear_validate_single.m) (no audio download required).

---

## License

Released under the [MIT License](LICENSE).
