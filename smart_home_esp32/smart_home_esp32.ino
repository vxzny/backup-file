/**
 * FIRMWARE SMART HOME ESP32 DEVKIT V1 (2 PINTU: LANTAI 1 & LANTAI 2)
 * Fitur Lengkap:
 * 1. Lampu 1 (Lampu Pijar 220V): AC Light Dimmer Phase-Angle Control (0-100% / 25%, 50%, 75%, 100%)
 *    menggunakan Zero-Cross Interrupt (GPIO 27) + Gate TRIAC (GPIO 14) & Hardware Timer 1 MHz.
 * 2. Lampu 2: 4 LED paralel dikontrol serentak via Relay CH2 (GPIO 32, Active-LOW).
 * 3. Kipas 12V: Dikontrol via Relay CH1 (GPIO 18, Active-LOW) + otomatisasi DHT22.
 * 4. Jemuran Otomatis: Servo SG90 (GPIO 13) + otomatisasi Sensor Hujan AO (GPIO 34).
 * 5. Pintu Utama (Lt. 1): Servo SG90 (GPIO 22) & Pintu Lantai 2: Servo SG90 (GPIO 23).
 */

#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <DHT.h>
#include <time.h>
#include "secrets.h"

// =========================================================================
// 0. SAKELAR ISOLASI MODUL (UBAH KE true JIKA HARDWARE/LIBRARY SIAP)
// =========================================================================
#define ENABLE_DHT22        false
#define ENABLE_RAIN_SENSOR  false
#define ENABLE_TTS_AUDIO    false

#if ENABLE_TTS_AUDIO
  #include <Audio.h>
#endif

// =========================================================================
// 1. PEMETAAN PIN GPIO (DOIT ESP32 DEVKIT V1)
// =========================================================================
#define PIN_SERVO_PINTU     22  // Micro Servo SG90 Pintu Utama (Lantai 1)
#define PIN_SERVO_PINTU2    23  // Micro Servo SG90 Pintu Lantai 2
#define PIN_SERVO_JEMURAN   13  // Micro Servo SG90 Jemuran Otomatis

// Modul Relay 2-Channel (Active-LOW)
#define PIN_RELAY_KIPAS     18  // Relay CH1 (IN1): Fan 12V
#define PIN_LAMPU_2         32  // Relay CH2 (IN2): 4 LED Lampu 2 (paralel, kontrol serentak)

// Modul RobotDyn AC Light Dimmer (Lampu 1 - Lampu Pijar 220V)
#define PIN_LAMPU_1_ZC      27  // Pin Zero-Cross Detector (Z-C)
#define PIN_LAMPU_1_GATE    14  // Pin Gate / PWM TRIAC (lebih cocok pin 16/17)

#define PIN_DHT22           26  // Sensor Suhu & Kelembapan DHT22
#define PIN_TOMBOL_FISIK    33  // Tombol Fisik Lampu 1 (INPUT_PULLUP ke GND)
#define PIN_SENSOR_HUJAN    34  // Pin AO Sensor Hujan (ADC1_CH6, Input-Only)

// Pin I2S untuk Modul Amplifier Speaker MAX98357A
#define I2S_LRC             25  // Pin LRC / WS
#define I2S_BCLK            21  // Pin BCLK
#define I2S_DOUT            19  // Pin DIN

// =========================================================================
// 2. KONFIGURASI AKTUATOR, DIMMER 50 HZ & SENSOR
// =========================================================================
const int PINTU_SUDUT_TUTUP   = 0;
const int PINTU_SUDUT_BUKA    = 90;

const int PINTU2_SUDUT_TUTUP  = 0;
const int PINTU2_SUDUT_BUKA   = 90;

const int JEMURAN_SUDUT_TUTUP = 0;
const int JEMURAN_SUDUT_BUKA  = 120;

// Logika Modul Relay 2-Channel (Active-LOW: LOW = Nyala, HIGH = Mati)
const uint8_t RELAY_ON_LEVEL   = LOW;
const uint8_t RELAY_OFF_LEVEL  = HIGH;

// Parameter AC Dimmer untuk Listrik PLN 50 Hz (1 setengah siklus = 10.000 us)
const uint32_t DIMMER_MIN_DELAY_US = 600;   // Kecerahan 99% (sangat terang)
const uint32_t DIMMER_MAX_DELAY_US = 8200;  // Kecerahan 1%  (redup hangat)
const uint32_t DIMMER_PULSE_US     = 60;    // Lebar pulsa pemicu gate TRIAC (60 us)

// Ambang batas ADC 12-bit (0-4095) untuk pin AO Sensor Hujan (VCC 3.3V)
const int RAIN_ADC_THRESHOLD = 2500;

#define DHT_TYPE            DHT22
const float SUHU_KIPAS_NYALA = 30.0;
const float SUHU_KIPAS_MATI  = 28.0;

// =========================================================================
// 3. DAFTAR TOPIC MQTT
// =========================================================================
const char* TOPIC_SUB_COMMAND       = "smarthome/+/command";
const char* TOPIC_SUB_TTS           = "smarthome/system/tts";

const char* TOPIC_JEMURAN_STATE     = "smarthome/jemuran/state";
const char* TOPIC_KIPAS_STATE       = "smarthome/kipas/state";
const char* TOPIC_LAMPU1_STATE      = "smarthome/lampu1/state";
const char* TOPIC_LAMPU2_STATE      = "smarthome/lampu2/state";
const char* TOPIC_PINTU_STATE       = "smarthome/pintu/state";
const char* TOPIC_PINTU2_STATE      = "smarthome/pintu2/state";

const char* TOPIC_SYS_AVAILABILITY  = "smarthome/system/availability";
const char* TOPIC_SYS_STATUS        = "smarthome/system/status";

// =========================================================================
// 4. OBJEK GLOBAL & VARIABEL STATUS
// =========================================================================
WiFiClientSecure secureClient;
PubSubClient mqttClient(secureClient);
Servo servoPintu;
Servo servoPintu2;
Servo servoJemuran;
DHT dht(PIN_DHT22, DHT_TYPE);

// Hardware Timer 1 MHz (1 tick = 1 us) untuk Phase-Angle Control AC Dimmer
hw_timer_t* dimmerHwTimer = nullptr;

enum DimmerTimerPhase : uint8_t {
  PHASE_IDLE = 0,
  PHASE_WAIT_FIRE = 1,
  PHASE_WAIT_PULSE_OFF = 2
};

volatile DimmerTimerPhase dimmerPhase  = PHASE_IDLE;
volatile int brightnessLampu1          = 0;     // 0% (mati) s/d 100% (terang penuh)
volatile uint32_t dimmerDelayUs        = 4400;  // Waktu tunda fasa terhitung (us)
volatile unsigned long lastZeroCrossUs = 0;
volatile uint32_t zcPulseCounter       = 0;
int lastNonZeroBrightness              = 100;

volatile unsigned long lastMqttActivityMs = 0;

#if ENABLE_TTS_AUDIO
  Audio audio;
  portMUX_TYPE ttsMux = portMUX_INITIALIZER_UNLOCKED;
  volatile bool hasNewTts = false;
  volatile bool forceStopTts = false;
  volatile unsigned long ttsPlayNotBeforeMs = 0;
  char queuedTtsUrl[512] = {0};

  void audio_info(const char *info) {
    Serial.printf("[AUDIO INFO] %s\n", info);
  }
  void audio_eof_mp3(const char *info) {
    Serial.printf("[AUDIO SELESAI] %s\n", info);
  }

  void audioTask(void* pvParameters) {
    char localUrl[512];
    for (;;) {
      bool shouldStop = false;
      bool shouldPlay = false;
      unsigned long nowMs = millis();

      portENTER_CRITICAL(&ttsMux);
      if (forceStopTts) {
        forceStopTts = false;
        shouldStop = true;
      }
      if (hasNewTts &&
          (long)(nowMs - ttsPlayNotBeforeMs) >= 0 &&
          (long)(nowMs - lastMqttActivityMs) >= 850) {
        hasNewTts = false;
        strncpy(localUrl, queuedTtsUrl, sizeof(localUrl) - 1);
        localUrl[sizeof(localUrl) - 1] = '\0';
        shouldPlay = true;
      }
      portEXIT_CRITICAL(&ttsMux);

      if (shouldStop) {
        audio.stopSong();
      }
      if (shouldPlay) {
        audio.stopSong();
        vTaskDelay(pdMS_TO_TICKS(20));
        audio.connecttohost(localUrl);
      }
      audio.loop();
      vTaskDelay(pdMS_TO_TICKS(5));
    }
  }
#endif

String stateJemuran = "CLOSED";
int    angleJemuran = JEMURAN_SUDUT_TUTUP;
String stateKipas   = "OFF";
String stateLampu1  = "OFF";
String stateLampu2  = "OFF";
String statePintu   = "CLOSED";
int    anglePintu   = PINTU_SUDUT_TUTUP;
String statePintu2  = "CLOSED";
int    anglePintu2  = PINTU2_SUDUT_TUTUP;

unsigned long lastReconnectAttempt = 0;
unsigned long lastTelemetryPublish = 0;
unsigned long lastZcCalcTime       = 0;
uint32_t lastZcSnapshot            = 0;
uint32_t measuredZcHz              = 0;
const unsigned long TELEMETRY_INTERVAL_MS = 10000;

int lastButtonReading = HIGH;
int stableButtonState = HIGH;
unsigned long lastDebounceTime = 0;
const unsigned long DEBOUNCE_DELAY_MS = 50;

int  lastRainAdc        = 4095;
bool isRainingConfirmed = false;
bool rawRainReading     = false;
unsigned long lastRainDebounceTime = 0;
const unsigned long RAIN_DEBOUNCE_MS = 1500;

unsigned long lastDhtCheckTime = 0;
const unsigned long DHT_CHECK_INTERVAL_MS = 2500;
bool manualFanOnLock  = false;
bool manualFanOffLock = false;

// =========================================================================
// 5. HARDWARE TIMER & INTERRUPT AC LIGHT DIMMER
// =========================================================================
#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  #define ARM_DIMMER_TIMER_US(us) do { \
    timerWrite(dimmerHwTimer, 0); \
    timerAlarm(dimmerHwTimer, (uint64_t)(us), false, 0); \
  } while (0)
#else
  #define ARM_DIMMER_TIMER_US(us) do { \
    timerWrite(dimmerHwTimer, 0); \
    timerAlarmWrite(dimmerHwTimer, (uint64_t)(us), false); \
    timerAlarmEnable(dimmerHwTimer); \
  } while (0)
#endif

void IRAM_ATTR onDimmerTimerISR() {
  if (dimmerPhase == PHASE_WAIT_FIRE) {
    if (brightnessLampu1 > 0 && brightnessLampu1 < 100) {
      digitalWrite(PIN_LAMPU_1_GATE, HIGH);
      dimmerPhase = PHASE_WAIT_PULSE_OFF;
      ARM_DIMMER_TIMER_US(DIMMER_PULSE_US);
    } else {
      dimmerPhase = PHASE_IDLE;
    }
  } else if (dimmerPhase == PHASE_WAIT_PULSE_OFF) {
    if (brightnessLampu1 < 100) {
      digitalWrite(PIN_LAMPU_1_GATE, LOW);
    }
    dimmerPhase = PHASE_IDLE;
  }
}

void IRAM_ATTR onZeroCrossISR() {
  unsigned long nowUs = micros();
  if (nowUs - lastZeroCrossUs < 7500) return;
  lastZeroCrossUs = nowUs;
  zcPulseCounter++;

  int level = brightnessLampu1;
  if (level <= 0) {
    dimmerPhase = PHASE_IDLE;
    digitalWrite(PIN_LAMPU_1_GATE, LOW);
    return;
  }
  if (level >= 100) {
    dimmerPhase = PHASE_IDLE;
    digitalWrite(PIN_LAMPU_1_GATE, HIGH);
    return;
  }

  digitalWrite(PIN_LAMPU_1_GATE, LOW);
  dimmerPhase = PHASE_WAIT_FIRE;
  ARM_DIMMER_TIMER_US(dimmerDelayUs);
}

void setupAcDimmer() {
  digitalWrite(PIN_LAMPU_1_GATE, LOW);
  pinMode(PIN_LAMPU_1_GATE, OUTPUT);
  pinMode(PIN_LAMPU_1_ZC, INPUT_PULLUP);

#if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
  dimmerHwTimer = timerBegin(1000000);
  timerAttachInterrupt(dimmerHwTimer, &onDimmerTimerISR);
#else
  dimmerHwTimer = timerBegin(2, 80, true);
  timerAttachInterrupt(dimmerHwTimer, &onDimmerTimerISR, true);
#endif

  attachInterrupt(digitalPinToInterrupt(PIN_LAMPU_1_ZC), onZeroCrossISR, RISING);
}

// =========================================================================
// 6. FUNGSI AUDIO TTS & UTILITAS TELEMETRI
// =========================================================================
String urlEncode(const String& str) {
  String encoded = "";
  encoded.reserve(str.length() * 2);
  for (unsigned int i = 0; i < str.length(); i++) {
    char c = str.charAt(i);
    if (c == ' ') {
      encoded += "%20";
    } else if (isalnum(c) || c == '-' || c == '_' || c == '.' || c == '~') {
      encoded += c;
    } else {
      char code1 = (c & 0xf) + '0';
      if ((c & 0xf) > 9) code1 = (c & 0xf) - 10 + 'A';
      c = (c >> 4) & 0xf;
      char code0 = c + '0';
      if (c > 9) code0 = c - 10 + 'A';
      encoded += '%';
      encoded += code0;
      encoded += code1;
    }
  }
  return encoded;
}

void stopActiveTts() {
#if ENABLE_TTS_AUDIO
  portENTER_CRITICAL(&ttsMux);
  hasNewTts = false;
  forceStopTts = true;
  portEXIT_CRITICAL(&ttsMux);
#endif
}

void speakTextOnSpeaker(const String& text) {
  if (text.length() == 0) return;
  String cleanText = text.substring(0, 120);

#if ENABLE_TTS_AUDIO
  if (String(TTS_PROXY_URL).indexOf("TEMPEL_SUBDOMAIN") >= 0) return;

  if (ESP.getMaxAllocHeap() < 45000) {
    Serial.printf("[TTS SKIP] Heap tidak cukup (%u B)\n", ESP.getMaxAllocHeap());
    return;
  }

  String fullUrl = String(TTS_PROXY_URL) + "?text=" + urlEncode(cleanText);
  Serial.printf("[TTS AUDIO] Antrean Core 1 (tunda 400ms): %s\n", cleanText.c_str());

  portENTER_CRITICAL(&ttsMux);
  strncpy(queuedTtsUrl, fullUrl.c_str(), sizeof(queuedTtsUrl) - 1);
  queuedTtsUrl[sizeof(queuedTtsUrl) - 1] = '\0';
  ttsPlayNotBeforeMs = millis() + 400;
  hasNewTts = true;
  portEXIT_CRITICAL(&ttsMux);
#else
  Serial.printf("[TTS NONAKTIF] Teks diterima: %s\n", cleanText.c_str());
#endif
}

unsigned long getUnixTimestamp() {
  time_t now;
  time(&now);
  return (now > 1700000000) ? (unsigned long)now : (millis() / 1000);
}

void publishDeviceState(const char* topic, const char* device, const String& state,
                        const char* source, const String& requestId,
                        int servoAngle = -1, const char* motorStatus = nullptr) {
  if (!mqttClient.connected()) return;

  JsonDocument doc;
  doc["device"]    = device;
  doc["state"]     = state;
  doc["online"]    = true;
  doc["source"]    = source;
  doc["timestamp"] = getUnixTimestamp();
  if (requestId.length() > 0) {
    doc["requestId"] = requestId;
  } else {
    doc["requestId"] = nullptr;
  }

  if (strcmp(device, "lampu1") == 0) {
    doc["brightness"] = brightnessLampu1;
  }

  JsonObject detail = doc["detail"].to<JsonObject>();
  if (servoAngle >= 0) detail["angle"] = servoAngle;
  if (motorStatus != nullptr) detail["motor"] = motorStatus;

  if (strcmp(device, "jemuran") == 0) {
    detail["raining"] = isRainingConfirmed;
    detail["rain"]    = isRainingConfirmed ? "BASAH" : "KERING";
    detail["rainAdc"] = lastRainAdc;
  } else if (strcmp(device, "lampu1") == 0) {
    detail["brightness"] = brightnessLampu1;
    detail["pwm"]        = map(brightnessLampu1, 0, 100, 0, 255);
    detail["delayUs"]    = (brightnessLampu1 > 0 && brightnessLampu1 < 100) ? dimmerDelayUs : 0;
    detail["zcHz"]       = measuredZcHz;
  } else if (strcmp(device, "lampu2") == 0) {
    detail["relayChannel"] = 2;
    detail["ledCount"]     = 4;
  }

  char buffer[420];
  size_t len = serializeJson(doc, buffer, sizeof(buffer));
  lastMqttActivityMs = millis();
  bool ok = mqttClient.publish(topic, (const uint8_t*)buffer, len, true);
  Serial.printf("[MQTT PUB] %s -> %s (%s)\n", topic, buffer, ok ? "OK" : "GAGAL");

  mqttClient.loop();
  yield();
}

void publishAllInitialStates() {
  publishDeviceState(TOPIC_JEMURAN_STATE, "jemuran", stateJemuran, "esp32", "", angleJemuran, "STANDBY");
  delay(60);
  publishDeviceState(TOPIC_KIPAS_STATE,   "kipas",   stateKipas,   "esp32", "");
  delay(60);
  publishDeviceState(TOPIC_LAMPU1_STATE,  "lampu1",  stateLampu1,  "esp32", "");
  delay(60);
  publishDeviceState(TOPIC_LAMPU2_STATE,  "lampu2",  stateLampu2,  "esp32", "");
  delay(60);
  publishDeviceState(TOPIC_PINTU_STATE,   "pintu",   statePintu,   "esp32", "", anglePintu, nullptr);
  delay(60);
  publishDeviceState(TOPIC_PINTU2_STATE,  "pintu2",  statePintu2,  "esp32", "", anglePintu2, nullptr);
  delay(60);
}

void publishSystemTelemetry() {
  if (!mqttClient.connected()) return;

  JsonDocument doc;
  doc["device"]           = MQTT_CLIENT_ID;
  doc["online"]           = true;
  doc["ip"]               = WiFi.localIP().toString();
  doc["rssi"]             = WiFi.RSSI();
  doc["uptimeSec"]        = millis() / 1000;
  doc["freeHeap"]         = ESP.getFreeHeap();
  doc["lampu1Brightness"] = brightnessLampu1;
  doc["zcHz"]             = measuredZcHz;
  doc["timestamp"]        = getUnixTimestamp();
  doc["raining"]          = isRainingConfirmed;
  doc["rainAdc"]          = lastRainAdc;

  if (ENABLE_DHT22) {
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t) && !isnan(h)) {
      doc["temperature"] = round(t * 10.0) / 10.0;
      doc["humidity"]    = round(h * 10.0) / 10.0;
    }
  }

  char buffer[420];
  size_t len = serializeJson(doc, buffer, sizeof(buffer));
  mqttClient.publish(TOPIC_SYS_STATUS, (const uint8_t*)buffer, len, true);
  mqttClient.loop();
}

// =========================================================================
// 7. EKSEKUSI AKTUATOR FISIK & KONFIRMASI INSTAN
// =========================================================================
void executeJemuran(const String& action, const String& source, const String& reqId) {
  if (action == "OPEN") {
    if (ENABLE_RAIN_SENSOR && isRainingConfirmed) {
      Serial.println("[JEMURAN] Perintah OPEN ditolak karena sensor hujan mendeteksi air.");
      servoJemuran.write(JEMURAN_SUDUT_TUTUP);
      angleJemuran = JEMURAN_SUDUT_TUTUP;
      stateJemuran = "CLOSED";
      publishDeviceState(TOPIC_JEMURAN_STATE, "jemuran", stateJemuran, "sensor-hujan", reqId, angleJemuran, "STANDBY");
      return;
    }
    servoJemuran.write(JEMURAN_SUDUT_BUKA);
    angleJemuran = JEMURAN_SUDUT_BUKA;
    stateJemuran = "OPEN";
    publishDeviceState(TOPIC_JEMURAN_STATE, "jemuran", stateJemuran, source.c_str(), reqId, angleJemuran, "STANDBY");
  } else if (action == "CLOSE") {
    servoJemuran.write(JEMURAN_SUDUT_TUTUP);
    angleJemuran = JEMURAN_SUDUT_TUTUP;
    stateJemuran = "CLOSED";
    publishDeviceState(TOPIC_JEMURAN_STATE, "jemuran", stateJemuran, source.c_str(), reqId, angleJemuran, "STANDBY");
  } else if (action == "STOP") {
    publishDeviceState(TOPIC_JEMURAN_STATE, "jemuran", stateJemuran, source.c_str(), reqId, angleJemuran, "STANDBY");
  }
}

void executeKipas(const String& action, const String& source, const String& reqId, bool isManual = false) {
  if (action == "ON") {
    digitalWrite(PIN_RELAY_KIPAS, RELAY_ON_LEVEL);
    stateKipas = "ON";
    if (isManual) { manualFanOnLock = true; manualFanOffLock = false; }
    publishDeviceState(TOPIC_KIPAS_STATE, "kipas", stateKipas, source.c_str(), reqId);
  } else if (action == "OFF") {
    digitalWrite(PIN_RELAY_KIPAS, RELAY_OFF_LEVEL);
    stateKipas = "OFF";
    if (isManual) { manualFanOffLock = true; manualFanOnLock = false; }
    publishDeviceState(TOPIC_KIPAS_STATE, "kipas", stateKipas, source.c_str(), reqId);
  }
}

void setLampu1Brightness(int targetPercent, const String& source, const String& reqId) {
  int clamped = constrain(targetPercent, 0, 100);

  if (clamped == 0) {
    brightnessLampu1 = 0;
    dimmerPhase = PHASE_IDLE;
    digitalWrite(PIN_LAMPU_1_GATE, LOW);
    stateLampu1 = "OFF";
  } else if (clamped >= 100) {
    lastNonZeroBrightness = 100;
    brightnessLampu1 = 100;
    dimmerPhase = PHASE_IDLE;
    digitalWrite(PIN_LAMPU_1_GATE, HIGH);
    stateLampu1 = "ON";
  } else {
    lastNonZeroBrightness = clamped;
    dimmerDelayUs = DIMMER_MAX_DELAY_US -
                    ((uint32_t)(clamped - 1) * (DIMMER_MAX_DELAY_US - DIMMER_MIN_DELAY_US)) / 98;
    brightnessLampu1 = clamped;
    stateLampu1 = "ON";
  }

  int pwm255 = map(brightnessLampu1, 0, 100, 0, 255);
  Serial.printf("[AC DIMMER] Lampu 1 -> %s (%d%% | PWM %d | Delay %lu us | ZC=%lu Hz)\n",
                stateLampu1.c_str(), brightnessLampu1, pwm255,
                (brightnessLampu1 > 0 && brightnessLampu1 < 100) ? (unsigned long)dimmerDelayUs : 0UL,
                (unsigned long)measuredZcHz);

  publishDeviceState(TOPIC_LAMPU1_STATE, "lampu1", stateLampu1, source.c_str(), reqId);
}

int parsePercentFromString(const String& rawStr) {
  String digits = "";
  for (unsigned int i = 0; i < rawStr.length(); i++) {
    if (isDigit(rawStr.charAt(i))) {
      digits += rawStr.charAt(i);
    }
  }
  if (digits.length() == 0) return -1;
  return digits.toInt();
}

void executeLampu1(const String& action, bool hasLevel, bool isPwmScale, int rawLevel,
                   const String& source, const String& reqId) {
  if (action == "OFF") {
    setLampu1Brightness(0, source, reqId);
    return;
  }

  if (hasLevel) {
    int percent = 0;
    if (isPwmScale || rawLevel > 100) {
      percent = map(constrain(rawLevel, 0, 255), 0, 255, 0, 100);
    } else {
      percent = constrain(rawLevel, 0, 100);
    }
    setLampu1Brightness(percent, source, reqId);
    return;
  }

  int actionPercent = parsePercentFromString(action);
  if (actionPercent >= 0) {
    setLampu1Brightness(actionPercent, source, reqId);
    return;
  }

  if (action == "LOW" || action == "REDUP") {
    setLampu1Brightness(25, source, reqId);
  } else if (action == "MEDIUM" || action == "SEDANG") {
    setLampu1Brightness(50, source, reqId);
  } else if (action == "HIGH" || action == "TERANG") {
    setLampu1Brightness(75, source, reqId);
  } else if (action == "MAX" || action == "FULL") {
    setLampu1Brightness(100, source, reqId);
  } else if (action == "ON" || action == "SET_BRIGHTNESS" || action == "SET_INTENSITY") {
    setLampu1Brightness(lastNonZeroBrightness > 0 ? lastNonZeroBrightness : 100, source, reqId);
  } else if (action == "DIM" || action == "DOWN") {
    int nextLevel = max(25, brightnessLampu1 - 25);
    setLampu1Brightness(nextLevel, source, reqId);
  } else if (action == "BRIGHTEN" || action == "UP") {
    int nextLevel = min(100, brightnessLampu1 + 25);
    setLampu1Brightness(nextLevel, source, reqId);
  }
}

void executeLampu2(const String& action, const String& source, const String& reqId) {
  if (action == "ON") {
    digitalWrite(PIN_LAMPU_2, RELAY_ON_LEVEL);
    stateLampu2 = "ON";
    Serial.println("[RELAY CH2] Lampu 2 (4 LED) -> ON");
    publishDeviceState(TOPIC_LAMPU2_STATE, "lampu2", stateLampu2, source.c_str(), reqId);
  } else if (action == "OFF") {
    digitalWrite(PIN_LAMPU_2, RELAY_OFF_LEVEL);
    stateLampu2 = "OFF";
    Serial.println("[RELAY CH2] Lampu 2 (4 LED) -> OFF");
    publishDeviceState(TOPIC_LAMPU2_STATE, "lampu2", stateLampu2, source.c_str(), reqId);
  }
}

void executePintu(const String& action, const String& source, const String& reqId) {
  if (action == "OPEN" || action == "UNLOCK") {
    servoPintu.write(PINTU_SUDUT_BUKA);
    anglePintu = PINTU_SUDUT_BUKA;
    statePintu = "OPEN";
    Serial.println("[SERVO] Pintu Utama (Lt. 1) -> OPEN");
    publishDeviceState(TOPIC_PINTU_STATE, "pintu", statePintu, source.c_str(), reqId, anglePintu, nullptr);
  } else if (action == "CLOSE" || action == "LOCK") {
    servoPintu.write(PINTU_SUDUT_TUTUP);
    anglePintu = PINTU_SUDUT_TUTUP;
    statePintu = "CLOSED";
    Serial.println("[SERVO] Pintu Utama (Lt. 1) -> CLOSED");
    publishDeviceState(TOPIC_PINTU_STATE, "pintu", statePintu, source.c_str(), reqId, anglePintu, nullptr);
  }
}

void executePintu2(const String& action, const String& source, const String& reqId) {
  if (action == "OPEN" || action == "UNLOCK") {
    servoPintu2.write(PINTU2_SUDUT_BUKA);
    anglePintu2 = PINTU2_SUDUT_BUKA;
    statePintu2 = "OPEN";
    Serial.println("[SERVO] Pintu Lantai 2 -> OPEN");
    publishDeviceState(TOPIC_PINTU2_STATE, "pintu2", statePintu2, source.c_str(), reqId, anglePintu2, nullptr);
  } else if (action == "CLOSE" || action == "LOCK") {
    servoPintu2.write(PINTU2_SUDUT_TUTUP);
    anglePintu2 = PINTU2_SUDUT_TUTUP;
    statePintu2 = "CLOSED";
    Serial.println("[SERVO] Pintu Lantai 2 -> CLOSED");
    publishDeviceState(TOPIC_PINTU2_STATE, "pintu2", statePintu2, source.c_str(), reqId, anglePintu2, nullptr);
  }
}

// =========================================================================
// 8. CALLBACK PENERIMA PESAN MQTT
// =========================================================================
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
  lastMqttActivityMs = millis();
  String topicStr = String(topic);
  String message;
  message.reserve(length + 1);
  for (unsigned int i = 0; i < length; i++) {
    message += (char)payload[i];
  }

  Serial.printf("[MQTT RX] %s -> %s\n", topic, message.c_str());

  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, message);
  if (err) {
    Serial.printf("[JSON ERROR] %s\n", err.c_str());
    return;
  }

  if (topicStr == TOPIC_SUB_TTS) {
    String ttsText = doc["text"] | "";
    speakTextOnSpeaker(ttsText);
    return;
  }

  stopActiveTts();

  String device = doc["device"] | "";
  String action = doc["action"] | "";
  String source = doc["source"] | "web";
  String reqId  = doc["requestId"] | "";

  action.toUpperCase();
  device.toLowerCase();

  if (device.length() == 0 && topicStr.startsWith("smarthome/") && topicStr.endsWith("/command")) {
    device = topicStr.substring(10, topicStr.length() - 8);
  }

  if (device == "jemuran") {
    executeJemuran(action, source, reqId);
  } else if (device == "kipas") {
    executeKipas(action, source, reqId, true);
  } else if (device == "lampu1") {
    bool hasLevel   = false;
    bool isPwmScale = (action == "SET_PWM");
    int rawLevel    = 0;

    JsonVariant v;
    if (!doc["brightness"].isNull()) {
      v = doc["brightness"];
    } else if (!doc["percent"].isNull()) {
      v = doc["percent"];
    } else if (!doc["intensity"].isNull()) {
      v = doc["intensity"];
    } else if (!doc["pwm"].isNull()) {
      v = doc["pwm"]; isPwmScale = true;
    } else if (!doc["level"].isNull()) {
      v = doc["level"];
    } else if (!doc["value"].isNull()) {
      v = doc["value"];
    } else if (!doc["detail"]["brightness"].isNull()) {
      v = doc["detail"]["brightness"];
    } else if (!doc["detail"]["percent"].isNull()) {
      v = doc["detail"]["percent"];
    } else if (!doc["detail"]["pwm"].isNull()) {
      v = doc["detail"]["pwm"]; isPwmScale = true;
    }

    if (!v.isNull()) {
      if (v.is<const char*>()) {
        int parsed = parsePercentFromString(String(v.as<const char*>()));
        if (parsed >= 0) { hasLevel = true; rawLevel = parsed; }
      } else {
        hasLevel = true; rawLevel = v.as<int>();
      }
    }

    executeLampu1(action, hasLevel, isPwmScale, rawLevel, source, reqId);
  } else if (device == "lampu2") {
    executeLampu2(action, source, reqId);
  } else if (device == "pintu") {
    executePintu(action, source, reqId);
  } else if (device == "pintu2") {
    executePintu2(action, source, reqId);
  }
}

// =========================================================================
// 9. TOMBOL FISIK, UJI SERIAL MONITOR, & OTOMATISASI SENSOR LOKAL
// =========================================================================
void handleSerialTestInput() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  if (cmd.length() == 0) return;

  int val = parsePercentFromString(cmd);
  if (val >= 0 && val <= 100) {
    Serial.printf("[SERIAL TEST] Mengatur Lampu 1 ke %d%%\n", val);
    setLampu1Brightness(val, "serial-test", "");
  }
}

void handlePhysicalButton() {
  int reading = digitalRead(PIN_TOMBOL_FISIK);
  if (reading != lastButtonReading) lastDebounceTime = millis();

  if ((millis() - lastDebounceTime) > DEBOUNCE_DELAY_MS) {
    if (reading != stableButtonState) {
      stableButtonState = reading;
      if (stableButtonState == LOW) {
        if (stateLampu1 == "OFF") {
          setLampu1Brightness(lastNonZeroBrightness > 0 ? lastNonZeroBrightness : 100, "physical-button", "");
          speakTextOnSpeaker("Lampu satu dinyalakan");
        } else {
          setLampu1Brightness(0, "physical-button", "");
          speakTextOnSpeaker("Lampu satu dimatikan");
        }
      }
    }
  }
  lastButtonReading = reading;
}

void handleRainSensorAutomation() {
  if (!ENABLE_RAIN_SENSOR) return;

  lastRainAdc = analogRead(PIN_SENSOR_HUJAN);
  bool currentWet = (lastRainAdc < RAIN_ADC_THRESHOLD);

  if (currentWet != rawRainReading) {
    rawRainReading = currentWet;
    lastRainDebounceTime = millis();
  }

  if ((millis() - lastRainDebounceTime) >= RAIN_DEBOUNCE_MS) {
    if (isRainingConfirmed != rawRainReading) {
      isRainingConfirmed = rawRainReading;
      Serial.printf("[RAIN SENSOR] ADC=%d -> %s\n",
                    lastRainAdc, isRainingConfirmed ? "HUJAN (BASAH)" : "KERING");

      if (isRainingConfirmed && stateJemuran != "CLOSED") {
        executeJemuran("CLOSE", "sensor-hujan", "");
        speakTextOnSpeaker("Hujan terdeteksi, jemuran ditutup otomatis");
      } else {
        publishDeviceState(TOPIC_JEMURAN_STATE, "jemuran", stateJemuran, "sensor-hujan", "", angleJemuran, "STANDBY");
      }
      publishSystemTelemetry();
    }
  }
}

void handleDht22FanAutomation() {
  if (!ENABLE_DHT22) return;
  if (millis() - lastDhtCheckTime < DHT_CHECK_INTERVAL_MS) return;
  lastDhtCheckTime = millis();

  float t = dht.readTemperature();
  if (isnan(t)) return;

  if (t < (SUHU_KIPAS_NYALA - 0.5)) manualFanOffLock = false;
  if (t > (SUHU_KIPAS_MATI + 0.5))  manualFanOnLock  = false;

  if (t >= SUHU_KIPAS_NYALA && stateKipas != "ON" && !manualFanOffLock) {
    executeKipas("ON", "sensor-dht22", "", false);
    speakTextOnSpeaker("Suhu ruangan panas, kipas dinyalakan otomatis");
  } else if (t <= SUHU_KIPAS_MATI && stateKipas != "OFF" && !manualFanOnLock) {
    executeKipas("OFF", "sensor-dht22", "", false);
    speakTextOnSpeaker("Suhu ruangan sejuk, kipas dimatikan otomatis");
  }
}

// =========================================================================
// 10. WI-FI (ANTI-SLEEP & STABIL), NTP, & RECONNECT MQTT TLS TERJADWAL
// =========================================================================
void connectWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  WiFi.setTxPower(WIFI_POWER_17dBm);

  Serial.print("[WIFI] Menghubungkan");
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.printf("\n[WIFI] Terhubung! IP: %s | RSSI: %d dBm\n",
                WiFi.localIP().toString().c_str(), WiFi.RSSI());
}

void setupWiFiAndTime() {
  connectWiFi();

  configTime(8 * 3600, 0, "pool.ntp.org", "time.nist.gov");
  time_t now = time(nullptr);
  int retry = 0;
  while (now < 1700000000 && retry < 20) {
    delay(400);
    now = time(nullptr);
    retry++;
  }
}

bool reconnectMqtt() {
  Serial.printf("[MQTT] Menghubungkan ke %s:%d (ID: %s)...\n", MQTT_BROKER, MQTT_PORT, MQTT_CLIENT_ID);
  bool connected = mqttClient.connect(
    MQTT_CLIENT_ID, MQTT_USER, MQTT_PASS,
    TOPIC_SYS_AVAILABILITY, 1, true, "offline"
  );

  if (connected) {
    Serial.println("[MQTT] Terhubung via TLS!");
    mqttClient.publish(TOPIC_SYS_AVAILABILITY, "online", true);
    mqttClient.loop();
    delay(40);

    bool subCmd = mqttClient.subscribe(TOPIC_SUB_COMMAND, 1);
    mqttClient.loop();
    delay(40);

    bool subTts = mqttClient.subscribe(TOPIC_SUB_TTS, 1);
    mqttClient.loop();
    delay(40);

    Serial.printf("[MQTT SUB] command=%s | tts=%s\n", subCmd ? "OK" : "GAGAL", subTts ? "OK" : "GAGAL");

    publishAllInitialStates();
    publishSystemTelemetry();
  } else {
    char tlsErr[100] = {0};
    int errCode = secureClient.lastError(tlsErr, sizeof(tlsErr));
    Serial.printf("[MQTT] Gagal konek, rc=%d | Heap=%u | TLS=%d (%s)\n",
                  mqttClient.state(), ESP.getFreeHeap(), errCode, tlsErr);
  }
  return connected;
}

// =========================================================================
// 11. SETUP & LOOP UTAMA (CORE 1)
// =========================================================================
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== BOOTING SMART HOME ESP32 DEVKIT V1 (2 PINTU + DIMMER 0-100%) ===");

  digitalWrite(PIN_RELAY_KIPAS, RELAY_OFF_LEVEL);
  pinMode(PIN_RELAY_KIPAS, OUTPUT);

  digitalWrite(PIN_LAMPU_2, RELAY_OFF_LEVEL);
  pinMode(PIN_LAMPU_2, OUTPUT);

  setupAcDimmer();

  pinMode(PIN_TOMBOL_FISIK, INPUT_PULLUP);
  pinMode(PIN_SENSOR_HUJAN, INPUT);

  if (ENABLE_RAIN_SENSOR) {
    lastRainAdc = analogRead(PIN_SENSOR_HUJAN);
    isRainingConfirmed = (lastRainAdc < RAIN_ADC_THRESHOLD);
    rawRainReading = isRainingConfirmed;
    Serial.printf("[RAIN INIT] ADC=%d -> %s\n",
                  lastRainAdc, isRainingConfirmed ? "HUJAN (BASAH)" : "KERING");
  }

  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(3);

  servoPintu.setPeriodHertz(50);
  servoPintu.attach(PIN_SERVO_PINTU, 500, 2400);
  servoPintu.write(PINTU_SUDUT_TUTUP);

  servoPintu2.setPeriodHertz(50);
  servoPintu2.attach(PIN_SERVO_PINTU2, 500, 2400);
  servoPintu2.write(PINTU2_SUDUT_TUTUP);

  servoJemuran.setPeriodHertz(50);
  servoJemuran.attach(PIN_SERVO_JEMURAN, 500, 2400);
  servoJemuran.write(JEMURAN_SUDUT_TUTUP);

  if (ENABLE_DHT22) dht.begin();

  setupWiFiAndTime();

  secureClient.setCACert(EMQX_ROOT_CA);
  secureClient.setHandshakeTimeout(15);
  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setCallback(onMqttMessage);
  mqttClient.setBufferSize(768);
  mqttClient.setKeepAlive(60);
  mqttClient.setSocketTimeout(15);

  reconnectMqtt();

#if ENABLE_TTS_AUDIO
  audio.setPinout(I2S_BCLK, I2S_LRC, I2S_DOUT);
  audio.setVolume(8);
  xTaskCreatePinnedToCore(audioTask, "AudioTask", 4096, NULL, 1, NULL, 1);
#endif
}

void loop() {
  unsigned long now = millis();

  if (now - lastZcCalcTime >= 1000) {
    uint32_t currentCount = zcPulseCounter;
    measuredZcHz = currentCount - lastZcSnapshot;
    lastZcSnapshot = currentCount;
    lastZcCalcTime = now;
  }

  if (WiFi.status() != WL_CONNECTED) {
    connectWiFi();
  }

  if (!mqttClient.connected()) {
    if (now - lastReconnectAttempt > 5000) {
      lastReconnectAttempt = now;
      if (reconnectMqtt()) lastReconnectAttempt = 0;
    }
  } else {
    mqttClient.loop();
  }

  handleSerialTestInput();
  handlePhysicalButton();
  handleRainSensorAutomation();
  handleDht22FanAutomation();

  if (mqttClient.connected() && (now - lastTelemetryPublish > TELEMETRY_INTERVAL_MS)) {
    lastTelemetryPublish = now;
    publishSystemTelemetry();
  }
}