/*
  BRACELET MONITOR - LILYGO T-QT / T-QT Pro ESP32-S3 4MB

  Target:
  - PlatformIO
  - Flash 4 MB / board env T-QT-Pro-N4R2
  - Display rotation = 3
  - Pinout sensor sesuai request:
      PIN_BAT_VOLT     4
      PIN_BTN_L        0
      PIN_BTN_R        47
      PIN_LCD_BL       10
      
      PIN_SCL          18
      PIN_SDA          16
      PIN_BUZZER       48
      PIN_SENSOR_TEMP  17

  Fitur:
  - Halaman loading / inisialisasi awal.
  - Tampilan dashboard 128x128 lebih rapi, full redraw via TFT_eSprite agar tidak saling timpa.
  - Mode D random-walk untuk uji UI dan alarm tanpa sensor.
  - Real mode MAX30102 + DS18B20.
  - Halaman setting alarm LOW/HIGH untuk HR dan temperatur, serta SpO2 LOW.
  - Penghapusan log dapat dilakukan dari halaman setting TFT dan web.
  - Offset suhu dapat diatur untuk koreksi pembacaan DS18B20.
  - Mode WiFi dapat diaktifkan/dimatikan dari setting alat; default OFF agar alat tidak panas saat offline.
  - Pantauan WEB via hotspot lokal / router WiFi mode STA jika WiFi mode ON.
  - Jika hotspot tidak tersedia, alat tetap berjalan offline dan retry koneksi berkala.
  - Pembacaan baterai difilter agar stabil, auto deep sleep jika < 3.0V.
  - Manual deep sleep memakai animasi progress bar saat tombol L ditahan, masuk sleep setelah tombol dilepas.
  - Export log ke PDF melalui halaman print browser.
  - Log ringkas disimpan di flash memory menggunakan LittleFS.
  - Setting tersimpan otomatis di Preferences.

  Catatan:
  - Ini prototipe monitoring, bukan alat medis terkalibrasi.
*/

#include <Arduino.h>
#include <Wire.h>
#include <TFT_eSPI.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <FS.h>
#include <LittleFS.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include "driver/adc.h"

#include "MAX30105.h"
#include "heartRate.h"
#include "spo2_algorithm.h"

// =====================================================
// PINOUT FINAL SESUAI REQUEST
// =====================================================
#define PIN_BAT_VOLT     4
#define PIN_BTN_L        0
#define PIN_BTN_R        47
#define PIN_LCD_BL       10
#define PIN_SCL          18
#define PIN_SDA          16
#define PIN_BUZZER       48
#define PIN_SENSOR_TEMP  17

// =====================================================
// SYSTEM CONFIG
// =====================================================
unsigned int DISPLAY_ROTATION = 3;
unsigned int displayRotation;

#define DEMO_MODE_DEFAULT      true
#define USE_REAL_SENSOR_IF_DEMO_OFF 1

#define WEB_MONITOR_ENABLE     1
#define WIFI_STA_SSID          "BRACELET"
#define WIFI_STA_PASS          "bracelet"
#define WIFI_ENABLE_DEFAULT    false
#define WIFI_CONNECT_TIMEOUT_MS 7000UL
#define WIFI_RETRY_INTERVAL_MS  30000UL

#define LOG_ENABLE             1
#define LOG_FILE_PATH          "/log.csv"
#define LOG_MAX_BYTES          65536UL
#define LOG_INTERVAL_MS        60000UL

#define UI_MAIN_INTERVAL_MS    120UL
#define UI_SETTING_INTERVAL_MS 100UL
#define DEMO_UPDATE_INTERVAL_MS 350UL
#define WEB_LOG_REFRESH_MS     60000UL

#define BATTERY_ADC_DIVIDER       2.0f
#define BATTERY_ADC_SAMPLES       15
#define BATTERY_FILTER_ALPHA      0.10f
#define BATTERY_LOW_SLEEP_V       3.00f
#define BATTERY_LOW_CONFIRM_MS    15000UL

// Display percentage calibration.
// Pada T-QT, PIN_BAT_VOLT membaca jalur VBAT/battery divider, bukan sensor USB murni.
// Jika alat diberi USB tanpa baterai, tegangan bisa terbaca sekitar 4.05V ke atas.
// Untuk tampilan operasional, nilai >= 4.05V dianggap FULL agar tidak tampil 91% saat USB supply.
#define BATTERY_PERCENT_EMPTY_V   3.10f
#define BATTERY_PERCENT_FULL_V    4.05f

#define SCR_W                  128
#define SCR_H                  128

// Backlight T-QT memakai level aktif LOW karena platformio.ini memakai TFT_BACKLIGHT_ON=0.
// Saat deep sleep, GPIO dapat kembali floating. Karena itu level OFF harus di-hold
// sebelum esp_deep_sleep_start() agar LED backlight benar-benar padam.
#define LCD_BL_ON              LOW
#define LCD_BL_OFF             HIGH

// =====================================================
// OBJECT
// =====================================================
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite spr = TFT_eSprite(&tft);
TwoWire I2Cport = TwoWire(1);
MAX30105 particleSensor;
OneWire oneWire(PIN_SENSOR_TEMP);
DallasTemperature tempSensor(&oneWire);
Preferences prefs;
WebServer server(80);

// =====================================================
// BACKLIGHT CONTROL
// =====================================================
void releaseBacklightHold()
{
  // Hold GPIO harus dilepas setelah wake/reset, jika tidak pin bisa tetap terkunci
  // pada level OFF dari sesi deep sleep sebelumnya.
  gpio_deep_sleep_hold_dis();
  gpio_hold_dis((gpio_num_t)PIN_LCD_BL);
}

void setBacklightOn()
{
  releaseBacklightHold();
  pinMode(PIN_LCD_BL, OUTPUT);
  digitalWrite(PIN_LCD_BL, LCD_BL_ON);
  gpio_set_direction((gpio_num_t)PIN_LCD_BL, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)PIN_LCD_BL, LCD_BL_ON == HIGH ? 1 : 0);
}

void setBacklightOff(bool holdDuringDeepSleep)
{
  pinMode(PIN_LCD_BL, OUTPUT);
  digitalWrite(PIN_LCD_BL, LCD_BL_OFF);
  gpio_set_direction((gpio_num_t)PIN_LCD_BL, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)PIN_LCD_BL, LCD_BL_OFF == HIGH ? 1 : 0);
  delay(20);

  if (holdDuringDeepSleep)
  {
    // Penting untuk ESP32-S3: tanpa hold, GPIO10 bisa floating saat deep sleep
    // sehingga backlight dapat menyala kembali walaupun sudah digitalWrite(OFF).
    gpio_hold_en((gpio_num_t)PIN_LCD_BL);
    gpio_deep_sleep_hold_en();
  }
}

//======================================================
// FAST ACQUISITION CONFIG
//======================================================

const byte MAX_LED_BRIGHTNESS = 180;

// jangan averaging di hardware
//const byte MAX_SAMPLE_AVG = 1;
const byte MAX_SAMPLE_AVG = 2;

// RED + IR
const byte MAX_LED_MODE = 2;

// jauh lebih cepat
//const int MAX_SAMPLE_RATE = 400;
const int MAX_SAMPLE_RATE = 300;

// pulse lebih sempit
const int MAX_PULSE_WIDTH = 215;

// dynamic range lebih besar
const int MAX_ADC_RANGE = 8192;



float hrFiltered=0;
float bpmRaw=0;
unsigned long lastSampleMicros=0;




const uint32_t FINGER_IR_THRESHOLD = 50000;
const uint16_t SPO2_BUFFER_SIZE = 100;
const uint16_t SPO2_CALC_INTERVAL_MS = 1000;

// =====================================================
// SENSOR DATA
// =====================================================
uint32_t irRing[SPO2_BUFFER_SIZE];
uint32_t redRing[SPO2_BUFFER_SIZE];
uint32_t irCalc[SPO2_BUFFER_SIZE];
uint32_t redCalc[SPO2_BUFFER_SIZE];

uint16_t spo2WriteIndex = 0;
uint16_t spo2SampleCount = 0;
unsigned long lastSpo2CalcMs = 0;

int32_t spo2Raw = 0;
int8_t spo2ValidRaw = 0;
int32_t algoHR = 0;
int8_t algoHRValid = 0;

bool demoMode = DEMO_MODE_DEFAULT;
bool sensorReady = false;
bool sensorError = false;
bool fingerDetected = false;
bool validSPO2 = false;

// HR
//======================================================
// HR FILTER ENGINE
//======================================================

long lastBeatMs = 0;

float bpmInstant = 0;

float bpmFiltered = 0;

int beatAvg = 0;

float signalMean = 0;

float signalAC = 0;

float signalQuality = 0;

const float EMA_ALPHA = 0.25f;

unsigned long lastBeatDetected = 0;

bool beatLock = false;


int lastValidHR = 0;
int lastValidSPO2 = 0;
float spo2Filtered = 0;

// TEMP
float tempBody = 0;
float tempFiltered = 0;
bool tempValid = false;
bool tempRequestPending = false;
unsigned long tempRequestMs = 0;
unsigned long lastTempCycleMs = 0;
const unsigned long TEMP_INTERVAL_MS = 1000;
const unsigned long TEMP_CONVERSION_MS = 220;
const float TEMP_ALPHA = 0.35;

// BATTERY
float batteryVolt = 0;
float batteryRawVolt = 0;
int batteryPercent = 0;
unsigned long lastBatteryMs = 0;
unsigned long batteryLowSinceMs = 0;
bool batterySleepTriggered = false;

// =====================================================
// ALARM PARAMETER DEFAULT
// =====================================================
int low_hr = 50;
int high_hr = 120;
int low_spo2 = 94;
float low_temp = 35.0;
float high_temp = 38.0;
float tempOffsetC = 0.0;   // Koreksi pembacaan suhu DS18B20, satuan Celsius. Nilai negatif dipakai jika sensor terbaca terlalu panas.

bool alarmActive = false;
bool alarmMuted = false;
unsigned long lastBeepMs = 0;

// =====================================================
// WEB MONITOR + FLASH LOG
// =====================================================
bool webReady = false;
bool fsReady = false;
bool wifiEnabled = WIFI_ENABLE_DEFAULT;
IPAddress webIP;
unsigned long lastLogMs = 0;
uint32_t logRecordCounter = 0;

enum WifiRunState : uint8_t
{
  WIFI_RUN_OFFLINE = 0,
  WIFI_RUN_CONNECTING,
  WIFI_RUN_CONNECTED
};

WifiRunState wifiRunState = WIFI_RUN_OFFLINE;
bool webRoutesConfigured = false;
bool webServerStarted = false;
unsigned long wifiAttemptStartMs = 0;
unsigned long lastWifiAttemptMs = 0;
unsigned long lastWifiStatusMs = 0;

// =====================================================
// UI STATE
// =====================================================
enum UiPage : uint8_t
{
  PAGE_MAIN = 0,
  PAGE_HR_LOW,
  PAGE_HR_HIGH,
  PAGE_SPO2_LOW,
  PAGE_TEMP_LOW,
  PAGE_TEMP_HIGH,
  PAGE_TEMP_OFFSET,
  PAGE_DISPLAY_ROTATION,
  PAGE_DEMO_MODE,
  PAGE_WIFI_MODE,
  PAGE_CLEAR_LOG,
  PAGE_COUNT
};

UiPage currentPage = PAGE_MAIN;
bool uiDirty = true;
bool settingDirty = false;
unsigned long lastUiMs = 0;
unsigned long lastInteractionMs = 0;
unsigned long lastSettingChangeMs = 0;
unsigned long savedBannerUntil = 0;
unsigned long lastDemoMs = 0;
unsigned long lastDemoToggleMs = 0;
unsigned long lastClearLogMs = 0;

// =====================================================
// BUTTON STATE
// =====================================================
struct ButtonState
{
  bool wasDown = false;
  bool longFired = false;
  unsigned long downMs = 0;
  unsigned long lastRepeatMs = 0;
};

ButtonState btnLeft;
ButtonState btnRight;

const unsigned long BTN_DEBOUNCE_MS = 35;
const unsigned long BTN_HOLD_MS = 650;
const unsigned long BTN_REPEAT_MS = 170;
const unsigned long SETTING_AUTO_EXIT_MS = 15000;

// Manual deep sleep dibuat berbasis progress hold agar tidak masuk sleep akibat bouncing.
const unsigned long SLEEP_HOLD_PROGRESS_MS = 2400;
const unsigned long SLEEP_ENTER_DELAY_MS   = 450;
const unsigned long SLEEP_PROGRESS_MIN_REDRAW_MS = 40;

bool sleepHoldActive = false;
bool sleepHoldCompleted = false;
unsigned long sleepHoldStartMs = 0;
unsigned long sleepLastRedrawMs = 0;
uint8_t sleepLastProgress = 255;

// =====================================================
// COLOR
// =====================================================
const uint16_t C_BG       = 0x0000;
const uint16_t C_PANEL    = 0x0841;
const uint16_t C_CARD     = 0x1082;
const uint16_t C_CARD_2   = 0x18E3;
const uint16_t C_BORDER   = 0x39E7;
const uint16_t C_TEXT     = TFT_WHITE;
const uint16_t C_MUTED    = 0x9CD3;
const uint16_t C_OK       = TFT_GREEN;
const uint16_t C_WARN     = TFT_ORANGE;
const uint16_t C_ALARM    = TFT_RED;
const uint16_t C_CYAN     = TFT_CYAN;
const uint16_t C_BLUE     = 0x04BF;
const uint16_t C_PURPLE   = 0x801F;
const uint16_t C_YELLOW   = TFT_YELLOW;
const uint16_t C_TEMP     = TFT_CYAN; // fokus suhu dibuat lebih jelas pada TFT kecil


// =====================================================
// FORWARD DECLARATION
// =====================================================
void sensorTask(void * parameter);
void displayTask(void * parameter);
void updateBattery();
float readBatteryVoltageFilteredSample();
void checkLowBatterySleep();
void goToLowBatterySleep();
void updateTemperatureAsync();
void updateDemoValues();
void updateAlarmState();
void updateAlarmBuzzer();
void drawCurrentPage();
void renderMainPage();
void renderSleepHoldPage(uint8_t progress, bool waitRelease);
void renderSleepEnteringPage();
void prepareHardwareForDeepSleep();
void handleMainLeftSleepButton(bool leftDown);
void resetSleepHoldState();
void renderSettingPage();
void renderBootScreen(const char* stepText, uint8_t progress, uint16_t stepColor = C_CYAN);
void handleButtons();
void adjustCurrentSetting(int dir);
void goToSleep();
void beep(uint16_t frequency, uint16_t duration);
void saveSettings();
void loadSettings();
bool initOpticalSensor();
void resetOpticalValues();
void setDemoMode(bool enabled);
void setWiFiMode(bool enabled);

void initFlashLog();
void ensureLogHeader();
void appendLogIfNeeded();
void clearLogFile();
String getLogTail(uint16_t maxLines);
String buildLiveJson();
String buildSettingsJson();
String jsonEscape(const String &src);
void configureWebRoutes();
void startWebServerIfNeeded();
void startWiFiAttempt();
void updateWiFiManager(bool force = false);
void handleWebClients();
String wifiDisplayText();
String wifiStatusName();
void handleRoot();
void handleLiveApi();
void handleLogsApi();
void handleDownloadLog();
void handlePrintLog();
void handleClearLog();
void handleSettingsApi();
void handleNotFound();

// =====================================================
// UTILITY
// =====================================================
float clampFloat(float value, float minValue, float maxValue)
{
  if (value < minValue) return minValue;
  if (value > maxValue) return maxValue;
  return value;
}

int calcBatteryPercent(float volt)
{
  // Ini adalah persentase indikator, bukan SOC Li-Ion presisi.
  // 4.05V ke atas dianggap 100% agar saat powered by USB tanpa baterai
  // tidak tampil 90-an persen. Auto sleep tetap memakai batas rendah 3.00V.
  if (volt >= BATTERY_PERCENT_FULL_V) return 100;
  if (volt <= BATTERY_PERCENT_EMPTY_V) return 0;

  int p = (int)(((volt - BATTERY_PERCENT_EMPTY_V) * 100.0f) /
                (BATTERY_PERCENT_FULL_V - BATTERY_PERCENT_EMPTY_V));
  return constrain(p, 0, 100);
}

String statusText()
{
  if (sensorError && !sensorReady && !demoMode) return "SENSOR ERR";
  if (!demoMode && !fingerDetected) return "NO FINGER";
  if (alarmActive && alarmMuted) return "MUTED";
  if (alarmActive) return "ALARM";
  if (!demoMode && (beatAvg <= 0 || !validSPO2)) return "READING";
  return "NORMAL";
}

uint16_t statusColor()
{
  if (alarmActive && !alarmMuted) return C_ALARM;
  if (alarmActive && alarmMuted) return C_WARN;
  if (!demoMode && !fingerDetected) return C_MUTED;
  if (!demoMode && (beatAvg <= 0 || !validSPO2)) return C_CYAN;
  return C_OK;
}

void markUiDirty()
{
  // Hanya menandai layar perlu digambar ulang.
  // Jangan reset lastInteractionMs di sini, karena data sensor/demo, WiFi,
  // saved banner, dan refresh UI juga memanggil fungsi ini. Jika di-reset
  // terus, halaman setting tidak akan pernah auto-kembali ke home.
  uiDirty = true;
}

void markUserInteraction()
{
  lastInteractionMs = millis();
  markUiDirty();
}

void markSettingChanged()
{
  settingDirty = true;
  lastSettingChangeMs = millis();
  markUserInteraction();
}

// =====================================================
// PREFERENCES
// =====================================================
void saveSettings()
{
  prefs.putInt("hr_low", low_hr);
  prefs.putInt("hr_high", high_hr);
  prefs.putInt("spo2_low", low_spo2);
  prefs.putFloat("tmp_low", low_temp);
  prefs.putFloat("tmp_high", high_temp);
  prefs.putFloat("tmp_offset", tempOffsetC);
  prefs.putUChar("rotation", displayRotation);
  prefs.putBool("demo", demoMode);
  prefs.putBool("wifi_en", wifiEnabled);
}

void loadSettings()
{
  low_hr = prefs.getInt("hr_low", 50);
  high_hr = prefs.getInt("hr_high", 120);
  low_spo2 = prefs.getInt("spo2_low", 94);
  low_temp = prefs.getFloat("tmp_low", 35.0);
  high_temp = prefs.getFloat("tmp_high", 38.0);
  tempOffsetC = prefs.getFloat("tmp_offset", 0.0);
  displayRotation = prefs.getUChar("rotation", DISPLAY_ROTATION);
  demoMode = prefs.getBool("demo", DEMO_MODE_DEFAULT);
  wifiEnabled = prefs.getBool("wifi_en", WIFI_ENABLE_DEFAULT);

  low_hr = constrain(low_hr, 30, 219);
  high_hr = constrain(high_hr, low_hr + 1, 220);

  low_spo2 = constrain(low_spo2, 70, 99);

  low_temp = clampFloat(low_temp, 25.0, 44.9);
  high_temp = clampFloat(high_temp, low_temp + 0.1, 45.0);
  tempOffsetC = clampFloat(tempOffsetC, -5.0, 5.0);
}

void autoSaveSettingsIfNeeded()
{
  if (!settingDirty) return;
  if (millis() - lastSettingChangeMs < 900) return;

  saveSettings();
  settingDirty = false;
  savedBannerUntil = millis() + 900;
  markUiDirty();
}

// =====================================================
// BUZZER
// =====================================================
void beep(uint16_t frequency, uint16_t duration)
{
  if (frequency == 0 || duration == 0) return;

  unsigned long startTime = millis();
  unsigned long halfPeriod = 1000000UL / frequency / 2;

  pinMode(PIN_BUZZER, OUTPUT);
  while (millis() - startTime < duration)
  {
    digitalWrite(PIN_BUZZER, HIGH);
    delayMicroseconds(halfPeriod);
    digitalWrite(PIN_BUZZER, LOW);
    delayMicroseconds(halfPeriod);
  }
  digitalWrite(PIN_BUZZER, LOW);
}

void updateAlarmState()
{
  bool hrAlarm = fingerDetected && beatAvg > 0 && (beatAvg < low_hr || beatAvg > high_hr);
  bool spo2Alarm = fingerDetected && validSPO2 && lastValidSPO2 > 0 && (lastValidSPO2 < low_spo2);
  bool tempAlarm = tempValid && (tempBody < low_temp || tempBody > high_temp);

  alarmActive = hrAlarm || spo2Alarm || tempAlarm;
}

void updateAlarmBuzzer()
{
  if (!alarmActive || alarmMuted) return;

  if (millis() - lastBeepMs >= 1000)
  {
    lastBeepMs = millis();
    beep(2400, 70);
  }
}

// =====================================================
// BATTERY
// =====================================================
float readBatteryVoltageFilteredSample()
{
  uint16_t samples[BATTERY_ADC_SAMPLES];

  for (uint8_t i = 0; i < BATTERY_ADC_SAMPLES; i++)
  {
    samples[i] = analogRead(PIN_BAT_VOLT);
    delayMicroseconds(350);
  }

  for (uint8_t i = 0; i < BATTERY_ADC_SAMPLES - 1; i++)
  {
    for (uint8_t j = i + 1; j < BATTERY_ADC_SAMPLES; j++)
    {
      if (samples[j] < samples[i])
      {
        uint16_t tmp = samples[i];
        samples[i] = samples[j];
        samples[j] = tmp;
      }
    }
  }

  uint16_t raw = samples[BATTERY_ADC_SAMPLES / 2];
  return ((float)raw * BATTERY_ADC_DIVIDER * 3.3f) / 4095.0f;
}

void checkLowBatterySleep()
{
  if (batterySleepTriggered) return;
  if (batteryVolt <= 0.5f) return;

  if (batteryVolt < BATTERY_LOW_SLEEP_V)
  {
    if (batteryLowSinceMs == 0) batteryLowSinceMs = millis();

    if (millis() - batteryLowSinceMs >= BATTERY_LOW_CONFIRM_MS)
    {
      batterySleepTriggered = true;
      goToLowBatterySleep();
    }
  }
  else
  {
    batteryLowSinceMs = 0;
  }
}

void updateBattery()
{
  
  if (millis() - lastBatteryMs < 1000) return;
  lastBatteryMs = millis();

  analogReadResolution(12);
#ifdef ADC_11db
  analogSetPinAttenuation(PIN_BAT_VOLT, ADC_11db);
#endif

  batteryRawVolt = readBatteryVoltageFilteredSample();

  if (batteryVolt <= 0.1f) batteryVolt = batteryRawVolt;
  else batteryVolt = (BATTERY_FILTER_ALPHA * batteryRawVolt) + ((1.0f - BATTERY_FILTER_ALPHA) * batteryVolt);

  batteryPercent = calcBatteryPercent(batteryVolt);
  checkLowBatterySleep();
}

// =====================================================
// TEMPERATURE, NON-BLOCKING DS18B20
// =====================================================
void updateTemperatureAsync()
{
  unsigned long now = millis();

  if (!tempRequestPending && now - lastTempCycleMs >= TEMP_INTERVAL_MS)
  {
    lastTempCycleMs = now;
    tempSensor.requestTemperatures();
    tempRequestMs = now;
    tempRequestPending = true;
    return;
  }

  if (tempRequestPending && now - tempRequestMs >= TEMP_CONVERSION_MS)
  {
    float raw = tempSensor.getTempCByIndex(0);
    tempRequestPending = false;

    if (raw == DEVICE_DISCONNECTED_C || raw < 10.0 || raw > 55.0) return;

    float corrected = raw + tempOffsetC;

    if (!tempValid)
    {
      tempFiltered = corrected;
      tempValid = true;
    }
    else
    {
      tempFiltered = (TEMP_ALPHA * corrected) + ((1.0 - TEMP_ALPHA) * tempFiltered);
    }

    tempBody = tempFiltered;
  }
}

// =====================================================
// DEMO MODE RANDOM WALK
// =====================================================
void updateDemoValues()
{
  if (!demoMode) return;
  if (millis() - lastDemoMs < DEMO_UPDATE_INTERVAL_MS) return;
  lastDemoMs = millis();

  static int demoHR = 82;
  static int demoSpO2 = 98;
  static float demoTemp = 36.6;

  demoHR += random(-3, 4);
  demoSpO2 += random(-1, 2);
  demoTemp += ((float)random(-2, 3)) * 0.05;

  demoHR = constrain(demoHR, 60, 108);
  demoSpO2 = constrain(demoSpO2, 95, 100);
  demoTemp = clampFloat(demoTemp, 36.1, 37.7);

  // Sesekali buat nilai melewati batas agar alarm bisa dites.
  if (random(0, 50) == 0) demoHR = random(48, 126);
  if (random(0, 60) == 0) demoSpO2 = random(92, 100);
  if (random(0, 70) == 0) demoTemp = random(355, 383) / 10.0;

  fingerDetected = true;
  validSPO2 = true;
  tempValid = true;

  beatAvg = demoHR;
  lastValidHR = demoHR;
  lastValidSPO2 = demoSpO2;
  tempBody = demoTemp;
  markUiDirty();
}

// =====================================================
// SPO2 ROLLING BUFFER
// =====================================================
void resetOpticalValues()
{
  beatAvg = 0;
  bpmInstant = 0;
  lastBeatMs = 0;
  //rateSpot = 0;
  //rateCount = 0;
  validSPO2 = false;
  spo2Filtered = 0;
  spo2SampleCount = 0;
  spo2WriteIndex = 0;
}
float calculateSignalQuality(uint32_t ir)
{
    static float mean = 0;
    static float noise = 0;

    float x = (float)ir;

    mean += (x - mean) * 0.02f;

    float ac = fabs(x - mean);

    noise += (ac - noise) * 0.05f;

    signalMean = mean;
    signalAC = noise;

    if(mean < 1)
        return 0;

    float pi = (noise / mean) * 100.0f;

    signalQuality = pi;

    return pi;
}

void processOpticalSample(uint32_t red, uint32_t ir)
{

  static uint8_t fingerScore = 0;

  if (ir > FINGER_IR_THRESHOLD)
  {
    if (fingerScore < 10) fingerScore++;
  }
  else
  {
    if (fingerScore > 0) fingerScore--;
  }

  bool nowFinger = fingerScore >= 6;

  if (!nowFinger)
  {
    if (fingerDetected) resetOpticalValues();
    fingerDetected = false;
    return;
  }

  fingerDetected = true;

  if (!nowFinger)
  {
    if (fingerDetected) resetOpticalValues();
    fingerDetected = false;
    return;
  }

  fingerDetected = true;

  // HR real-time dari IR sample.
  if(checkForBeat(ir))
  {
      long now = millis();

      if(lastBeatMs>0)
      {
          long delta = now-lastBeatMs;

          bpmInstant = 60000.0f/(float)delta;

          if(bpmInstant>45 && bpmInstant<180)
          {
              if(!beatLock)
              {
                  bpmFiltered = bpmInstant;
                  beatLock = true;
              }
              else
              {
                  bpmFiltered +=
                      EMA_ALPHA *
                      (bpmInstant-bpmFiltered);
              }

              beatAvg = round(bpmFiltered);

              lastValidHR = beatAvg;

              lastBeatDetected = now;
          }
      }

      lastBeatMs = now;
  }

  // Simpan rolling buffer untuk SpO2.
  redRing[spo2WriteIndex] = red;
  irRing[spo2WriteIndex] = ir;
  spo2WriteIndex = (spo2WriteIndex + 1) % SPO2_BUFFER_SIZE;
  if (spo2SampleCount < SPO2_BUFFER_SIZE) spo2SampleCount++;

  unsigned long now = millis();
  if (spo2SampleCount < SPO2_BUFFER_SIZE) return;
  if (now - lastSpo2CalcMs < SPO2_CALC_INTERVAL_MS) return;

  lastSpo2CalcMs = now;

  uint16_t start = spo2WriteIndex;
  for (uint16_t i = 0; i < SPO2_BUFFER_SIZE; i++)
  {
    uint16_t idx = (start + i) % SPO2_BUFFER_SIZE;
    redCalc[i] = redRing[idx];
    irCalc[i] = irRing[idx];
  }

  maxim_heart_rate_and_oxygen_saturation(
    irCalc,
    SPO2_BUFFER_SIZE,
    redCalc,
    &spo2Raw,
    &spo2ValidRaw,
    &algoHR,
    &algoHRValid
  );

  if (spo2ValidRaw && spo2Raw >= 70 && spo2Raw <= 100)
  {
    float s = (float)spo2Raw;
    if (spo2Filtered <= 0) spo2Filtered = s;
    else spo2Filtered = (0.70 * spo2Filtered) + (0.30 * s);

    lastValidSPO2 = constrain((int)(spo2Filtered + 0.5), 70, 100);
    validSPO2 = true;
  }
  else
  {
      if(millis()-lastSpo2CalcMs>8000)
      {
          validSPO2=false;
      }
  }
}

// =====================================================
// TFT UI - SPRITE FULL REDRAW
// =====================================================
void drawBatteryIcon(int x, int y, int percent)
{
  spr.drawRoundRect(x, y, 20, 9, 2, C_TEXT);
  spr.fillRect(x + 20, y + 3, 2, 3, C_TEXT);
  spr.fillRect(x + 2, y + 2, 16, 5, C_PANEL);

  int fillW = map(percent, 0, 100, 0, 16);
  uint16_t c = percent <= 20 ? C_ALARM : (percent <= 40 ? C_WARN : C_OK);
  if (fillW > 0) spr.fillRect(x + 2, y + 2, fillW, 5, c);
}

void drawWifiIconSmall(int x, int y, uint16_t color)
{
  // Icon WiFi 10x9, dibuat manual agar ringan dan tidak bergantung font simbol.
  spr.drawLine(x + 0, y + 4, x + 4, y + 0, color);
  spr.drawLine(x + 4, y + 0, x + 8, y + 4, color);
  spr.drawLine(x + 2, y + 5, x + 4, y + 3, color);
  spr.drawLine(x + 4, y + 3, x + 6, y + 5, color);
  spr.fillCircle(x + 4, y + 7, 1, color);
}

void drawThermoIconSmall(int x, int y, uint16_t color)
{
  // Icon termometer 12x22.
  spr.drawRoundRect(x + 4, y, 5, 15, 2, color);
  spr.fillCircle(x + 6, y + 17, 5, color);
  spr.fillRoundRect(x + 5, y + 8, 3, 10, 1, color);
  spr.drawFastVLine(x + 10, y + 2, 12, color);
  spr.drawFastHLine(x + 10, y + 2, 3, color);
  spr.drawFastHLine(x + 10, y + 6, 2, color);
  spr.drawFastHLine(x + 10, y + 10, 3, color);
}

void drawHeader()
{
  spr.fillRoundRect(2, 1, 124, 15, 4, C_PANEL);
  spr.drawRoundRect(2, 1, 124, 15, 4, C_BORDER);
  spr.drawFastHLine(5, 16, 118, C_CYAN);

  // Layar 128 px terlalu sempit untuk teks penuh + icon, jadi judul dipadatkan.
  spr.setTextColor(C_CYAN, C_PANEL);
  spr.drawString("BRACELET", 7, 5, 1);
  spr.drawString("MON", 57, 5, 1);

  spr.setTextColor(demoMode ? C_YELLOW : (sensorReady ? C_OK : C_ALARM), C_PANEL);
  spr.drawString(demoMode ? "D" : "R", 79, 5, 1);

  uint16_t wifiColor = webReady ? C_OK : (wifiRunState == WIFI_RUN_CONNECTING ? C_WARN : C_MUTED);
  drawWifiIconSmall(92, 4, wifiColor);

  drawBatteryIcon(106, 4, batteryPercent);
}

String hrDisplayValue()
{
  if (!fingerDetected || beatAvg <= 0) return "--";
  return String(beatAvg);
}

String spo2DisplayValue()
{
  if (!fingerDetected || !validSPO2 || lastValidSPO2 <= 0) return "--";
  return String(lastValidSPO2);
}

String tempDisplayValue()
{
  if (!tempValid) return "--.-C";
  return String(tempBody, 1) + "C";
}

void drawTempPrimaryPanel(int x, int y, int w, int h, bool alarm, bool inactive)
{
  // Panel suhu adalah fokus utama. Warna normal dibuat cyan/putih agar lebih terbaca
  // pada TFT kecil; merah hanya dipakai saat alarm suhu.
  uint16_t accent = alarm ? C_ALARM : C_TEMP;
  uint16_t valueColor = inactive ? C_MUTED : (alarm ? C_ALARM : C_TEXT);
  uint16_t labelColor = inactive ? C_MUTED : (alarm ? C_ALARM : C_TEXT);

  spr.fillRoundRect(x, y, w, h, 10, C_CARD);
  spr.drawRoundRect(x, y, w, h, 10, accent);
  spr.drawFastHLine(x + 10, y + h - 2, w - 20, accent);

  drawThermoIconSmall(x + 10, y + 13, inactive ? C_MUTED : accent);

  spr.setTextColor(labelColor, C_CARD);
  spr.drawString("BODY TEMP", x + 34, y + 8, 1);

  spr.setTextColor(valueColor, C_CARD);
  spr.drawCentreString(tempDisplayValue(), x + (w / 2) + 8, y + 21, 4);
}

void drawSmallMetricPanel(int x, int y, int w, int h, const char* label, const String& value, const char* unit, uint16_t accent, bool alarm, bool inactive)
{
  // Panel HR/SpO2 dibuat sekunder dan teks dinaikkan agar tidak menyentuh border.
  uint16_t border = alarm ? C_ALARM : accent;
  uint16_t valueColor = inactive ? C_MUTED : (alarm ? C_ALARM : C_TEXT);

  spr.fillRoundRect(x, y, w, h, 6, C_CARD_2);
  spr.drawRoundRect(x, y, w, h, 6, border);
  spr.drawFastHLine(x + 5, y + h - 2, w - 10, C_CARD_2); // memberi ruang aman bawah

  spr.setTextColor(inactive ? C_MUTED : accent, C_CARD_2);
  spr.drawString(label, x + 7, y + 2, 1);

  spr.setTextColor(valueColor, C_CARD_2);
  spr.drawString(value, x + 8, y + 10, 2);

  spr.setTextColor(inactive ? C_MUTED : accent, C_CARD_2);
  spr.drawRightString(unit, x + w - 7, y + 18, 1);
}

void drawMainFooter()
{
  // Footer tanpa border kotak penuh supaya teks ALARM dan IP tidak menimpa garis.
  const int x = 4, y = 106, w = 120, h = 21;
  uint16_t statColor = statusColor();

  spr.fillRoundRect(x, y, w, h, 4, C_PANEL);
  spr.drawFastHLine(x + 4, y, w - 8, statColor);

  String stat = statusText();
  if (stat == "NORMAL") stat = "ALARM: OK";
  else if (stat == "ALARM") stat = "ALARM: ON";
  else if (stat == "MUTED") stat = "ALARM: MUTE";
  else if (stat == "NO FINGER") stat = "NO FINGER";

  spr.setTextColor(statColor, C_PANEL);
  spr.drawString(stat, x + 6, y + 3, 1);

  String ipText = wifiDisplayText();
  ipText.replace("IP:", "IP ");
  if (ipText.length() > 19) ipText = ipText.substring(0, 19);

  uint16_t ipColor = webReady ? C_OK : (wifiRunState == WIFI_RUN_CONNECTING ? C_WARN : C_MUTED);
  spr.setTextColor(ipColor, C_PANEL);
  spr.drawString(ipText, x + 6, y + 12, 1);
}

void renderMainPage()
{
  updateAlarmState();

  bool hrInactive = !fingerDetected || beatAvg <= 0;
  bool spo2Inactive = !fingerDetected || !validSPO2 || lastValidSPO2 <= 0;
  bool tempInactive = !tempValid;

  bool hrAlarm = !hrInactive && (beatAvg < low_hr || beatAvg > high_hr);
  bool spo2Alarm = !spo2Inactive && (lastValidSPO2 < low_spo2);
  bool tempAlarm = !tempInactive && (tempBody < low_temp || tempBody > high_temp);

  spr.fillSprite(C_BG);
  drawHeader();

  // Layout direvisi agar tidak ada teks yang menimpa garis.
  drawTempPrimaryPanel(4, 20, 120, 51, tempAlarm, tempInactive);
  drawSmallMetricPanel(4, 74, 58, 29, "HR", hrDisplayValue(), "bpm", C_CYAN, hrAlarm, hrInactive);
  drawSmallMetricPanel(66, 74, 58, 29, "SpO2", spo2DisplayValue(), "%", C_OK, spo2Alarm, spo2Inactive);
  drawMainFooter();

  spr.pushSprite(0, 0);
}

String pageTitle(UiPage page)
{
  switch (page)
  {
    case PAGE_HR_LOW: return "HR LOW";
    case PAGE_HR_HIGH: return "HR HIGH";
    case PAGE_SPO2_LOW: return "SpO2 LOW";
    case PAGE_TEMP_LOW: return "TEMP LOW";
    case PAGE_TEMP_HIGH: return "TEMP HIGH";
    case PAGE_TEMP_OFFSET: return "TEMP OFFSET";
    case PAGE_DISPLAY_ROTATION: return "DISPLAY";
    case PAGE_DEMO_MODE: return "MODE D/R";
    case PAGE_WIFI_MODE: return "WIFI MODE";
    case PAGE_CLEAR_LOG: return "CLEAR LOG";
    default: return "SETTING";
  }
}

String pageValue(UiPage page)
{
  switch (page)
  {
    case PAGE_HR_LOW: return String(low_hr);
    case PAGE_HR_HIGH: return String(high_hr);
    case PAGE_SPO2_LOW: return String(low_spo2);
    case PAGE_TEMP_LOW: return String(low_temp, 1);
    case PAGE_TEMP_HIGH: return String(high_temp, 1);
    case PAGE_TEMP_OFFSET: return String(tempOffsetC, 1);
    case PAGE_DEMO_MODE: return demoMode ? "D" : "R";
    case PAGE_WIFI_MODE: return wifiEnabled ? "ON" : "OFF";
    case PAGE_CLEAR_LOG: return fsReady ? "READY" : "NO FS";
    case PAGE_DISPLAY_ROTATION:
    switch(displayRotation)
      {
          case 0: return "NORMAL";
          case 1: return "RIGHT";
          case 2: return "UPSIDE";
          case 3: return "LEFT";
      }

    return "LEFT";
    default: return "";
  }
}

String pageUnit(UiPage page)
{
  switch (page)
  {
    case PAGE_HR_LOW:
    case PAGE_HR_HIGH:
      return "bpm";
    case PAGE_SPO2_LOW:
      return "%";
    case PAGE_TEMP_LOW:
    case PAGE_TEMP_HIGH:
    case PAGE_TEMP_OFFSET:
      return "C";
    case PAGE_DISPLAY_ROTATION:
    return "";
    default:
      return "";
  }
}

uint16_t pageAccent(UiPage page)
{
  switch (page)
  {
    case PAGE_HR_LOW:
    case PAGE_HR_HIGH:
      return C_CYAN;
    case PAGE_SPO2_LOW:
      return C_OK;
    case PAGE_TEMP_LOW:
    case PAGE_TEMP_HIGH:
    case PAGE_TEMP_OFFSET:
      return C_PURPLE;
    case PAGE_DISPLAY_ROTATION:
      return TFT_CYAN;
    case PAGE_DEMO_MODE:
      return C_YELLOW;
    case PAGE_WIFI_MODE:
      return wifiEnabled ? C_OK : C_MUTED;
    case PAGE_CLEAR_LOG:
      return C_ALARM;
    default:
      return C_BLUE;
  }
}

void renderSettingPage()
{
  uint16_t accent = pageAccent(currentPage);

  spr.fillSprite(C_BG);

  spr.fillRoundRect(2, 1, 124, 17, 5, accent);
  spr.setTextColor(TFT_BLACK, accent);
  spr.drawCentreString("SYSTEM SETTING", 64, 5, 1);

  spr.setTextColor(C_MUTED, C_BG);
  String idx = String((int)currentPage) + "/" + String((int)PAGE_COUNT - 1);
  spr.drawRightString(idx, 124, 23, 1);

  spr.setTextColor(accent, C_BG);
  spr.drawCentreString(pageTitle(currentPage), 64, 27, 2);

  spr.fillRoundRect(9, 49, 110, 38, 8, C_CARD);
  spr.drawRoundRect(9, 49, 110, 38, 8, accent);

  spr.setTextColor(C_TEXT, C_CARD);
  spr.drawCentreString(pageValue(currentPage), 59, 55, 4);

  String unit = pageUnit(currentPage);
  if (unit.length() > 0)
  {
    spr.setTextColor(C_MUTED, C_CARD);
    spr.drawString(unit, 94, 70, 1);
  }

  spr.setTextColor(C_MUTED, C_BG);
  if (currentPage == PAGE_DEMO_MODE)
  {
    spr.drawCentreString("HOLD +/- TO SWITCH", 64, 92, 1);
    spr.drawCentreString("R:NEXT   L:BACK", 64, 105, 1);
  }
  else if (currentPage == PAGE_CLEAR_LOG)
  {
    spr.drawCentreString("HOLD R TO CLEAR", 64, 92, 1);
    spr.drawCentreString("L:BACK   R:MAIN", 64, 105, 1);
  }
  else
  {
    spr.drawCentreString("HOLD R:+   HOLD L:-", 64, 92, 1);
    spr.drawCentreString("R:NEXT   L:BACK", 64, 105, 1);
  }

  if (settingDirty)
  {
    spr.setTextColor(C_WARN, C_BG);
    spr.drawCentreString("SAVING...", 64, 118, 1);
  }
  else if (millis() < savedBannerUntil)
  {
    spr.setTextColor(C_OK, C_BG);
    spr.drawCentreString(currentPage == PAGE_CLEAR_LOG ? "CLEARED" : "SAVED", 64, 118, 1);
  }
  else
  {
    unsigned long elapsed = millis() - lastInteractionMs;
    int remainSec = 0;
    if (elapsed < SETTING_AUTO_EXIT_MS)
      remainSec = (int)((SETTING_AUTO_EXIT_MS - elapsed + 999) / 1000);

    spr.setTextColor(C_MUTED, C_BG);
    String autoExitText = "AUTO EXIT " + String(remainSec) + "s";
    spr.drawCentreString(autoExitText, 64, 118, 1);
  }

  spr.pushSprite(0, 0);
}

void renderBootScreen(const char* stepText, uint8_t progress, uint16_t stepColor)
{
  progress = constrain(progress, 0, 100);

  spr.fillSprite(C_BG);

  spr.fillRoundRect(8, 10, 112, 22, 7, C_PANEL);
  spr.drawRoundRect(8, 10, 112, 22, 7, C_CYAN);
  spr.setTextColor(C_CYAN, C_PANEL);
  spr.drawCentreString("BRACELET MONITOR", 64, 16, 1);

  spr.setTextColor(C_TEXT, C_BG);
  spr.drawCentreString("INITIALIZING", 64, 43, 2);

  spr.setTextColor(stepColor, C_BG);
  spr.drawCentreString(stepText, 64, 64, 1);

  spr.drawRoundRect(14, 84, 100, 12, 3, C_BORDER);
  int fillW = map(progress, 0, 100, 0, 96);
  if (fillW > 0) spr.fillRoundRect(16, 86, fillW, 8, 2, stepColor);

  spr.setTextColor(C_MUTED, C_BG);
  spr.drawCentreString(String(progress) + "%", 64, 102, 1);
  //spr.drawCentreString("T-QT 4MB  ROT:3", 64, 117, 1);
  String rotName;
  switch(displayRotation)
  {
      case 0: rotName="NORMAL"; break;
      case 1: rotName="RIGHT"; break;
      case 2: rotName="UPSIDE"; break;
      default: rotName="LEFT"; break;
  }

  spr.drawCentreString(
      "ROT : " + rotName,
      64,
      117,
      1
  );

  spr.pushSprite(0, 0);
}

void drawCurrentPage()
{
  if (currentPage == PAGE_MAIN) renderMainPage();
  else renderSettingPage();

  uiDirty = false;
}

// =====================================================
// UI NAVIGATION AND SETTING ADJUSTMENT
// =====================================================
void nextPage()
{
  if (currentPage == PAGE_MAIN) currentPage = PAGE_HR_LOW;
  else if (currentPage == PAGE_CLEAR_LOG) currentPage = PAGE_MAIN;
  else currentPage = (UiPage)((uint8_t)currentPage + 1);

  markUiDirty();
}

void prevPage()
{
  if (currentPage == PAGE_MAIN) return;
  else if (currentPage == PAGE_HR_LOW) currentPage = PAGE_MAIN;
  else currentPage = (UiPage)((uint8_t)currentPage - 1);

  markUiDirty();
}

void setDemoMode(bool enabled)
{
  if (demoMode == enabled) return;

  demoMode = enabled;
  resetOpticalValues();

  if (demoMode)
  {
    fingerDetected = true;
    validSPO2 = true;
    tempValid = true;
    if (sensorReady) particleSensor.shutDown();
    sensorReady = false;
    sensorError = false;
  }
  else
  {
    tempValid = false;
    tempRequestPending = false;
#if USE_REAL_SENSOR_IF_DEMO_OFF
    sensorReady = initOpticalSensor();
    sensorError = !sensorReady;
#else
    sensorReady = false;
    sensorError = true;
#endif
    fingerDetected = false;
    validSPO2 = false;
  }
}

void setWiFiMode(bool enabled)
{
  if (wifiEnabled == enabled) return;

  wifiEnabled = enabled;

  if (wifiEnabled)
  {
    lastWifiAttemptMs = 0;
    wifiRunState = WIFI_RUN_OFFLINE;
    startWiFiAttempt();
  }
  else
  {
    webReady = false;
    webIP = IPAddress(0, 0, 0, 0);
    wifiRunState = WIFI_RUN_OFFLINE;
    WiFi.disconnect(true, false);
    WiFi.mode(WIFI_OFF);
    Serial.println("WiFi mode OFF. Device running offline.");
  }

  markUiDirty();
}

void adjustCurrentSetting(int dir)
{
  switch (currentPage)
  {
    case PAGE_HR_LOW:
      low_hr = constrain(low_hr + dir, 30, high_hr - 1);
      break;

    case PAGE_HR_HIGH:
      high_hr = constrain(high_hr + dir, low_hr + 1, 220);
      break;

    case PAGE_SPO2_LOW:
      low_spo2 = constrain(low_spo2 + dir, 70, 99);
      break;

    case PAGE_TEMP_LOW:
      low_temp = clampFloat(low_temp + (dir * 0.1), 25.0, high_temp - 0.1);
      break;

    case PAGE_TEMP_HIGH:
      high_temp = clampFloat(high_temp + (dir * 0.1), low_temp + 0.1, 45.0);
      break;

    case PAGE_TEMP_OFFSET:
      tempOffsetC = clampFloat(tempOffsetC + (dir * 0.1), -5.0, 5.0);
      break;
    case PAGE_DISPLAY_ROTATION:
      if(dir>0){
          displayRotation++;
          if(displayRotation>3)
              displayRotation=0;
      }
      else
      {
        if(displayRotation==0)
          displayRotation=3;
        else
          displayRotation--;
      }

      tft.setRotation(displayRotation);
      prefs.putUChar("rotation", displayRotation);

      spr.deleteSprite();
      spr.createSprite(SCR_W,SCR_H);

      markSettingChanged();

      return;

    case PAGE_DEMO_MODE:
      if (millis() - lastDemoToggleMs > 1000)
      {
        lastDemoToggleMs = millis();
        setDemoMode(!demoMode);
        markSettingChanged();
        beep(demoMode ? 1800 : 1200, 70);
      }
      return;

    case PAGE_WIFI_MODE:
      if (millis() - lastDemoToggleMs > 1000)
      {
        lastDemoToggleMs = millis();
        setWiFiMode(!wifiEnabled);
        markSettingChanged();
        beep(wifiEnabled ? 1900 : 900, 70);
      }
      return;

    case PAGE_CLEAR_LOG:
      if (dir > 0 && millis() - lastClearLogMs > 1500)
      {
        lastClearLogMs = millis();
        clearLogFile();
        savedBannerUntil = millis() + 1200;
        beep(2400, 90);
        markUiDirty();
      }
      return;

    default:
      return;
  }

  markSettingChanged();
  beep(dir > 0 ? 2100 : 1500, 25);
}

// =====================================================
// BUTTON HANDLER
// =====================================================
enum BtnEvent : uint8_t
{
  BTN_NONE = 0,
  BTN_LEFT_SHORT,
  BTN_LEFT_LONG,
  BTN_RIGHT_SHORT,
  BTN_RIGHT_LONG
};

BtnEvent pollButton(ButtonState &b, bool isDown, BtnEvent shortEv, BtnEvent longEv)
{
  unsigned long now = millis();

  if (isDown && !b.wasDown)
  {
    b.wasDown = true;
    b.longFired = false;
    b.downMs = now;
    b.lastRepeatMs = now;
    return BTN_NONE;
  }

  if (isDown && b.wasDown)
  {
    if (now - b.downMs >= BTN_HOLD_MS && now - b.lastRepeatMs >= BTN_REPEAT_MS)
    {
      b.longFired = true;
      b.lastRepeatMs = now;
      return longEv;
    }
    return BTN_NONE;
  }

  if (!isDown && b.wasDown)
  {
    unsigned long pressMs = now - b.downMs;
    bool wasLong = b.longFired;

    b.wasDown = false;
    b.longFired = false;

    if (!wasLong && pressMs >= BTN_DEBOUNCE_MS) return shortEv;
  }

  return BTN_NONE;
}

void handleButtonEvent(BtnEvent ev)
{
  if (ev == BTN_NONE) return;
  lastInteractionMs = millis();

  if (currentPage == PAGE_MAIN)
  {
    if (ev == BTN_RIGHT_SHORT)
    {
      nextPage();
    }
    else if (ev == BTN_LEFT_SHORT)
    {
      alarmMuted = !alarmMuted;
      beep(alarmMuted ? 1200 : 1800, 60);
      markUiDirty();
    }
    else if (ev == BTN_LEFT_LONG)
    {
      // Manual deep sleep tidak lagi dieksekusi langsung dari event long-press.
      // Proses sleep dikendalikan oleh handleMainLeftSleepButton() agar ada
      // progress bar, wajib menunggu tombol dilepas, dan lebih tahan bouncing.
    }
    return;
  }

  // Halaman setting.
  if (ev == BTN_RIGHT_SHORT) nextPage();
  else if (ev == BTN_LEFT_SHORT) prevPage();
  else if (ev == BTN_RIGHT_LONG) adjustCurrentSetting(+1);
  else if (ev == BTN_LEFT_LONG) adjustCurrentSetting(-1);
}

void handleButtons()
{
  bool leftDown = digitalRead(PIN_BTN_L) == LOW;
  bool rightDown = digitalRead(PIN_BTN_R) == LOW;

  // Pada halaman utama, tombol L dipakai untuk dua fungsi:
  // - tekan singkat  : mute/unmute alarm
  // - tahan sampai bar penuh lalu lepas: masuk deep sleep
  // Tombol L di halaman utama tidak memakai pollButton() supaya tidak ada
  // event long-press berulang yang bisa langsung memicu sleep karena bouncing.
  if (currentPage == PAGE_MAIN)
  {
    handleMainLeftSleepButton(leftDown);

    // Saat proses hold-to-sleep aktif, abaikan tombol kanan dan jangan pindah halaman.
    if (sleepHoldActive) return;

    // Reset state poll tombol kiri agar short-press dari handler manual tidak dobel.
    btnLeft.wasDown = false;
    btnLeft.longFired = false;

    BtnEvent evR = pollButton(btnRight, rightDown, BTN_RIGHT_SHORT, BTN_RIGHT_LONG);
    handleButtonEvent(evR);
    return;
  }

  resetSleepHoldState();

  BtnEvent evL = pollButton(btnLeft, leftDown, BTN_LEFT_SHORT, BTN_LEFT_LONG);
  BtnEvent evR = pollButton(btnRight, rightDown, BTN_RIGHT_SHORT, BTN_RIGHT_LONG);

  handleButtonEvent(evL);
  handleButtonEvent(evR);
}


// =====================================================
// MANUAL DEEP SLEEP HOLD ANIMATION
// =====================================================
void resetSleepHoldState()
{
  if (!sleepHoldActive && !sleepHoldCompleted) return;

  sleepHoldActive = false;
  sleepHoldCompleted = false;
  sleepHoldStartMs = 0;
  sleepLastRedrawMs = 0;
  sleepLastProgress = 255;
  markUiDirty();
}

void renderSleepHoldPage(uint8_t progress, bool waitRelease)
{
  progress = constrain(progress, 0, 100);

  spr.fillSprite(C_BG);

  spr.drawFastHLine(6, 7, 116, C_CYAN);
  spr.setTextColor(C_CYAN, C_BG);
  spr.drawCentreString("SLEEP MODE", 64, 15, 2);

  if (waitRelease)
  {
    spr.setTextColor(C_YELLOW, C_BG);
    spr.drawCentreString("BAR COMPLETE", 64, 39, 1);
    spr.setTextColor(C_TEXT, C_BG);
    spr.drawCentreString("RELEASE L BUTTON", 64, 54, 2);
  }
  else
  {
    spr.setTextColor(C_TEXT, C_BG);
    spr.drawCentreString("HOLD L BUTTON", 64, 39, 2);
    spr.setTextColor(C_MUTED, C_BG);
    spr.drawCentreString("TO ENTER DEEP SLEEP", 64, 57, 1);
  }

  const int barX = 12;
  const int barY = 80;
  const int barW = 104;
  const int barH = 16;
  const int fillW = map(progress, 0, 100, 0, barW - 4);
  uint16_t fillColor = waitRelease ? C_YELLOW : C_CYAN;

  spr.drawRoundRect(barX, barY, barW, barH, 5, C_BORDER);
  if (fillW > 0)
  {
    spr.fillRoundRect(barX + 2, barY + 2, fillW, barH - 4, 4, fillColor);
  }

  spr.setTextColor(waitRelease ? C_YELLOW : C_CYAN, C_BG);
  spr.drawCentreString(String(progress) + "%", 64, 101, 1);

  spr.setTextColor(C_MUTED, C_BG);
  spr.drawCentreString("WAKE: PRESS L", 64, 116, 1);
  spr.pushSprite(0, 0);
}

void renderSleepEnteringPage()
{
  spr.fillSprite(C_BG);
  spr.setTextColor(C_CYAN, C_BG);
  spr.drawCentreString("PREPARING", 64, 26, 2);
  spr.setTextColor(C_TEXT, C_BG);
  spr.drawCentreString("DEEP SLEEP", 64, 50, 2);
  spr.setTextColor(C_MUTED, C_BG);
  spr.drawCentreString("SENSORS OFF", 64, 78, 1);
  spr.drawCentreString("DISPLAY OFF", 64, 92, 1);
  spr.drawCentreString("RELEASED OK", 64, 108, 1);
  spr.pushSprite(0, 0);
}

void handleMainLeftSleepButton(bool leftDown)
{
  unsigned long now = millis();

  if (leftDown)
  {
    if (!sleepHoldActive)
    {
      sleepHoldActive = true;
      sleepHoldCompleted = false;
      sleepHoldStartMs = now;
      sleepLastRedrawMs = 0;
      sleepLastProgress = 255;
      lastInteractionMs = now;
      beep(1400, 25);
    }

    unsigned long elapsed = now - sleepHoldStartMs;
    uint8_t progress = (uint8_t)constrain((elapsed * 100UL) / SLEEP_HOLD_PROGRESS_MS, 0UL, 100UL);

    if (progress >= 100 && !sleepHoldCompleted)
    {
      sleepHoldCompleted = true;
      progress = 100;
      beep(2200, 60);
    }

    if (progress != sleepLastProgress || now - sleepLastRedrawMs >= SLEEP_PROGRESS_MIN_REDRAW_MS)
    {
      sleepLastProgress = progress;
      sleepLastRedrawMs = now;
      renderSleepHoldPage(progress, sleepHoldCompleted);
    }
    return;
  }

  if (!sleepHoldActive) return;

  unsigned long pressMs = now - sleepHoldStartMs;
  bool completed = sleepHoldCompleted;

  sleepHoldActive = false;
  sleepHoldCompleted = false;
  sleepHoldStartMs = 0;
  sleepLastRedrawMs = 0;
  sleepLastProgress = 255;

  if (completed)
  {
    // Tombol sudah dilepas. Kondisi ini mencegah ESP32 langsung wake-up lagi
    // karena wake source deep sleep memakai level LOW pada tombol L.
    renderSleepEnteringPage();
    beep(1900, 70);
    delay(SLEEP_ENTER_DELAY_MS);
    goToSleep();
    return;
  }

  // Jika dilepas sebelum bar penuh, dianggap sebagai tombol L pendek untuk mute/unmute.
  if (pressMs >= BTN_DEBOUNCE_MS)
  {
    lastInteractionMs = now;
    alarmMuted = !alarmMuted;
    beep(alarmMuted ? 1200 : 1800, 60);
  }

  markUiDirty();
}

// =====================================================
// TASKS
// =====================================================
void sensorTask(void * parameter)
{
  while(true)
  {
      if(!demoMode && sensorReady)
      {
          particleSensor.check();

          while(particleSensor.available())
          {
              processOpticalSample(
                  particleSensor.getRed(),
                  particleSensor.getIR()
              );

              particleSensor.nextSample();
          }

          taskYIELD();
      }
      else
      {
          vTaskDelay(20);
      }
  }
}

void displayTask(void * parameter)
{
  while (true)
  {
    handleButtons();

    // Saat bar hold-to-sleep sedang berjalan, jangan redraw dashboard/setting
    // agar animasi tidak tertimpa oleh render halaman utama.
    if (sleepHoldActive)
    {
      digitalWrite(PIN_BUZZER, LOW);
      taskYIELD();
      continue;
    }

    updateAlarmBuzzer();
    autoSaveSettingsIfNeeded();

    if (currentPage != PAGE_MAIN && millis() - lastInteractionMs > SETTING_AUTO_EXIT_MS)
    {
      currentPage = PAGE_MAIN;
      markUiDirty();
    }

    if (savedBannerUntil > 0 && millis() >= savedBannerUntil)
    {
      savedBannerUntil = 0;
      markUiDirty();
    }

    unsigned long interval = (currentPage == PAGE_MAIN) ? UI_MAIN_INTERVAL_MS : UI_SETTING_INTERVAL_MS;
    if (uiDirty || millis() - lastUiMs >= interval)
    {
      lastUiMs = millis();
      drawCurrentPage();
    }

    taskYIELD();;
  }
}

// =====================================================
// SLEEP
// =====================================================
void prepareHardwareForDeepSleep()
{
  // Simpan setting terakhir jika masih ada perubahan tertunda.
  if (settingDirty)
  {
    saveSettings();
    settingDirty = false;
  }

  // Matikan alarm dan buzzer lebih dulu.
  alarmMuted = true;
  alarmActive = false;
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);

#if WEB_MONITOR_ENABLE
  // Matikan web server dan WiFi agar konsumsi daya dan panas turun.
  if (webServerStarted)
  {
    server.stop();
    webServerStarted = false;
  }
#endif
  webReady = false;
  wifiRunState = WIFI_RUN_OFFLINE;
  webIP = IPAddress(0, 0, 0, 0);
  WiFi.disconnect(true, false);
  WiFi.mode(WIFI_OFF);

  // Matikan MAX30102. Jika sensor real tidak aktif, pemanggilan ini dilewati.
  if (sensorReady)
  {
    particleSensor.shutDown();
    delay(15);
  }
  sensorReady = false;
  sensorError = false;

  // Lepaskan bus I2C sensor optik.
  I2Cport.end();
  pinMode(PIN_SDA, INPUT);
  pinMode(PIN_SCL, INPUT);

  // DS18B20 tidak punya mode shutdown via library jika VCC sensor tetap tersambung.
  // Minimal bus datanya dilepas. Untuk benar-benar mematikan DS18B20, VCC sensor
  // perlu disuplai dari GPIO/load switch terpisah.
  pinMode(PIN_SENSOR_TEMP, INPUT);

  // ADC baterai dilepas sebagai input sebelum sleep.
  pinMode(PIN_BAT_VOLT, INPUT);

  // Perintah display sleep untuk controller TFT, lalu matikan backlight.
  // 0x28 = Display OFF, 0x10 = Sleep IN pada keluarga ST77xx/GC9xxx.
  tft.writecommand(0x28);
  delay(20);
  tft.writecommand(0x10);
  delay(20);
  setBacklightOff(true);
}

void goToSleep()
{
  spr.fillSprite(C_BG);
  spr.setTextColor(C_TEXT, C_BG);
  spr.drawCentreString("DEEP SLEEP", 64, 34, 2);
  spr.setTextColor(C_CYAN, C_BG);
  spr.drawCentreString("SYSTEM OFF", 64, 58, 2);
  spr.setTextColor(C_MUTED, C_BG);
  spr.drawCentreString("MAX30102 OFF", 64, 82, 1);
  spr.drawCentreString("TFT BACKLIGHT OFF", 64, 96, 1);
  spr.drawCentreString("PRESS L TO WAKE", 64, 113, 1);
  spr.pushSprite(0, 0);

  beep(1800, 90);
  delay(250);

  prepareHardwareForDeepSleep();

  // Wake hanya setelah tombol L ditekan lagi. Karena masuk sleep dilakukan setelah
  // tombol dilepas, risiko wake-up langsung akibat tombol masih LOW menjadi kecil.
  esp_sleep_enable_ext1_wakeup((1ULL << PIN_BTN_L), ESP_EXT1_WAKEUP_ALL_LOW);
  esp_deep_sleep_start();
}

void goToLowBatterySleep()
{
  spr.fillSprite(C_BG);
  spr.setTextColor(C_ALARM, C_BG);
  spr.drawCentreString("LOW BATTERY", 64, 38, 2);
  spr.setTextColor(C_TEXT, C_BG);
  spr.drawCentreString(String(batteryVolt, 2) + "V", 64, 60, 4);
  spr.setTextColor(C_MUTED, C_BG);
  spr.drawCentreString("AUTO DEEP SLEEP", 64, 92, 1);
  spr.drawCentreString("PRESS L TO WAKE", 64, 108, 1);
  spr.pushSprite(0, 0);

  for (uint8_t i = 0; i < 2; i++)
  {
    beep(900, 80);
    delay(120);
  }

  delay(250);
  prepareHardwareForDeepSleep();

  esp_sleep_enable_ext1_wakeup((1ULL << PIN_BTN_L), ESP_EXT1_WAKEUP_ALL_LOW);
  esp_deep_sleep_start();
}

// =====================================================
// MAX30102 INIT, FIXED I2C PIN
// =====================================================
bool initOpticalSensor()
{
    I2Cport.end();
    delay(10);

    I2Cport.begin(PIN_SDA,PIN_SCL,400000);

    delay(20);

    if(!particleSensor.begin(I2Cport,I2C_SPEED_FAST))
    {
        Serial.println("MAX30102 ERROR");
        return false;
    }

    particleSensor.setup(
        MAX_LED_BRIGHTNESS,
        MAX_SAMPLE_AVG,
        MAX_LED_MODE,
        MAX_SAMPLE_RATE,
        MAX_PULSE_WIDTH,
        MAX_ADC_RANGE
    );

    //particleSensor.setPulseAmplitudeRed(80);
    //particleSensor.setPulseAmplitudeIR(80);
    particleSensor.setPulseAmplitudeRed(120);   //192
    particleSensor.setPulseAmplitudeIR (120);

    particleSensor.setPulseAmplitudeGreen(0);

    particleSensor.clearFIFO();

    // isi FIFO dahulu
    delay(30);

    while(particleSensor.available())
        particleSensor.nextSample();

    Serial.println("MAX30102 READY");

    return true;
}


// =====================================================
// FLASH LOG - LittleFS
// =====================================================
void ensureLogHeader()
{
  if (!fsReady) return;

  if (!LittleFS.exists(LOG_FILE_PATH))
  {
    fs::File f = LittleFS.open(LOG_FILE_PATH, "w");
    if (!f) return;
    f.println("no,uptime_s,mode,hr_bpm,spo2_pct,temp_c,batt_v,batt_pct,alarm,status");
    f.close();
    return;
  }

  fs::File f = LittleFS.open(LOG_FILE_PATH, "r");
  if (!f) return;
  size_t sz = f.size();
  f.close();

  if (sz == 0 || sz > LOG_MAX_BYTES)
  {
    clearLogFile();
  }
}

void clearLogFile()
{
  if (!fsReady) return;
  if (LittleFS.exists(LOG_FILE_PATH)) LittleFS.remove(LOG_FILE_PATH);

  fs::File f = LittleFS.open(LOG_FILE_PATH, "w");
  if (!f) return;
  f.println("no,uptime_s,mode,hr_bpm,spo2_pct,temp_c,batt_v,batt_pct,alarm,status");
  f.close();
  logRecordCounter = 0;
}

void initFlashLog()
{
#if LOG_ENABLE
  fsReady = LittleFS.begin(true);
  if (!fsReady)
  {
    Serial.println("LittleFS mount failed");
    return;
  }

  ensureLogHeader();
  Serial.println("LittleFS ready for log");
#endif
}

void appendLogIfNeeded()
{
#if LOG_ENABLE
  if (!fsReady) return;
  if (millis() - lastLogMs < LOG_INTERVAL_MS) return;
  lastLogMs = millis();

  ensureLogHeader();

  String st = statusText();
  st.replace(",", " ");

  fs::File f = LittleFS.open(LOG_FILE_PATH, "a");
  if (!f) return;

  logRecordCounter++;
  f.printf("%lu,%lu,%s,%d,%d,%.1f,%.2f,%d,%d,%s\n",
           (unsigned long)logRecordCounter,
           (unsigned long)(millis() / 1000UL),
           demoMode ? "D" : "R",
           beatAvg,
           validSPO2 ? lastValidSPO2 : 0,
           tempValid ? tempBody : -99.9,
           batteryVolt,
           batteryPercent,
           alarmActive ? 1 : 0,
           st.c_str());
  f.close();
#endif
}

String getLogTail(uint16_t maxLines)
{
  if (!fsReady || !LittleFS.exists(LOG_FILE_PATH)) return "log belum tersedia";

  fs::File f = LittleFS.open(LOG_FILE_PATH, "r");
  if (!f) return "gagal membuka log";

  String data = f.readString();
  f.close();

  if (data.length() == 0) return "log kosong";

  String header = "no,uptime_s,mode,hr_bpm,spo2_pct,temp_c,batt_v,batt_pct,alarm,status\n";

  int end = data.length() - 1;
  while (end > 0 && (data[end] == '\n' || data[end] == '\r')) end--;

  int pos = end;
  uint16_t lines = 0;
  while (pos > 0 && lines < maxLines)
  {
    if (data[pos] == '\n') lines++;
    pos--;
  }

  String body = data.substring(pos + 1, end + 1);
  if (body.startsWith("no,uptime")) return body;
  return header + body;
}

// =====================================================
// WEB MONITOR
// =====================================================
String jsonEscape(const String &src)
{
  String out;
  out.reserve(src.length() + 8);

  for (uint16_t i = 0; i < src.length(); i++)
  {
    char c = src[i];
    if (c == '"') out += "\\\"";
    else if (c == '\\') out += "\\\\";
    else if (c == '\n') out += "\\n";
    else if (c == '\r') out += "";
    else out += c;
  }

  return out;
}

String buildLiveJson()
{
  updateAlarmState();

  bool hrVisible = fingerDetected && beatAvg > 0;
  bool spo2Visible = fingerDetected && validSPO2 && lastValidSPO2 > 0;
  bool tempVisible = tempValid;

  bool hrAlarmNow = hrVisible && (beatAvg < low_hr || beatAvg > high_hr);
  bool spo2AlarmNow = spo2Visible && (lastValidSPO2 < low_spo2);
  bool tempAlarmNow = tempVisible && (tempBody < low_temp || tempBody > high_temp);

  String mode = demoMode ? "D" : "R";
  String st = statusText();

  String json = "{";
  json += "\"mode\":\"" + mode + "\",";
  json += "\"status\":\"" + jsonEscape(st) + "\",";
  json += "\"hr\":" + String(hrVisible ? beatAvg : 0) + ",";
  json += "\"spo2\":" + String(spo2Visible ? lastValidSPO2 : 0) + ",";
  json += "\"temp\":" + String(tempVisible ? tempBody : -99.9, 1) + ",";
  json += "\"battery_v\":" + String(batteryVolt, 2) + ",";
  json += "\"battery_pct\":" + String(batteryPercent) + ",";
  json += "\"battery_raw_v\":" + String(batteryRawVolt, 2) + ",";
  json += "\"power_full\":" + String((batteryVolt >= BATTERY_PERCENT_FULL_V) ? "true" : "false") + ",";
  json += "\"battery_low\":" + String((batteryVolt < BATTERY_LOW_SLEEP_V) ? "true" : "false") + ",";
  json += "\"alarm\":" + String(alarmActive ? "true" : "false") + ",";
  json += "\"hr_alarm\":" + String(hrAlarmNow ? "true" : "false") + ",";
  json += "\"spo2_alarm\":" + String(spo2AlarmNow ? "true" : "false") + ",";
  json += "\"temp_alarm\":" + String(tempAlarmNow ? "true" : "false") + ",";
  json += "\"muted\":" + String(alarmMuted ? "true" : "false") + ",";
  json += "\"sensor_ready\":" + String(sensorReady ? "true" : "false") + ",";
  json += "\"fs_ready\":" + String(fsReady ? "true" : "false") + ",";
  json += "\"wifi_connected\":" + String(webReady ? "true" : "false") + ",";
  json += "\"wifi_enable\":" + String(wifiEnabled ? "true" : "false") + ",";
  json += "\"wifi_status\":\"" + wifiStatusName() + "\",";
  json += "\"wifi_ssid\":\"" WIFI_STA_SSID "\",";
  json += "\"wifi_rssi\":" + String(webReady ? WiFi.RSSI() : 0) + ",";
  json += "\"uptime_s\":" + String(millis() / 1000UL) + ",";
  json += "\"ip\":\"" + (webReady ? webIP.toString() : String("OFFLINE")) + "\",";
  json += "\"limit_hr_low\":" + String(low_hr) + ",";
  json += "\"limit_hr_high\":" + String(high_hr) + ",";
  json += "\"limit_spo2_low\":" + String(low_spo2) + ",";
  json += "\"limit_temp_low\":" + String(low_temp, 1) + ",";
  json += "\"limit_temp_high\":" + String(high_temp, 1) + ",";
  json += "\"temp_offset\":" + String(tempOffsetC, 1);
  json += "}";
  return json;
}

String buildSettingsJson()
{
  String json = "{";
  json += "\"hr_low\":" + String(low_hr) + ",";
  json += "\"hr_high\":" + String(high_hr) + ",";
  json += "\"spo2_low\":" + String(low_spo2) + ",";
  json += "\"temp_low\":" + String(low_temp, 1) + ",";
  json += "\"temp_high\":" + String(high_temp, 1) + ",";
  json += "\"temp_offset\":" + String(tempOffsetC, 1) + ",";
  json += "\"demo\":" + String(demoMode ? "true" : "false") + ",";
  json += "\"wifi_enable\":" + String(wifiEnabled ? "true" : "false");
  json += "}";
  return json;
}

const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRACELET MONITOR</title>
<style>
  :root{
    --bg:#070b16;--bg2:#0b1224;--panel:#10192f;--panel2:#151f38;
    --line:#263653;--line2:#33486d;--text:#eaf2ff;--muted:#8fa3c7;
    --blue:#4c7dff;--cyan:#25d6ff;--green:#31d983;--yellow:#ffd166;--red:#ff4d5e;
    --shadow:0 20px 70px rgba(0,0,0,.35);--radius:22px;
  }
  *{box-sizing:border-box} html{scroll-behavior:smooth}
  body{margin:0;min-height:100vh;font-family:Inter,Segoe UI,Arial,sans-serif;color:var(--text);background:
    radial-gradient(circle at 20% -10%,rgba(37,214,255,.22),transparent 34%),
    radial-gradient(circle at 90% 5%,rgba(76,125,255,.18),transparent 35%),linear-gradient(180deg,var(--bg),#050712 70%)}
  .shell{width:min(1180px,calc(100% - 28px));margin:0 auto;padding:22px 0 32px}
  .hero{display:grid;grid-template-columns:1.2fr .8fr;gap:16px;align-items:stretch;margin-bottom:16px}
  .brand{position:relative;overflow:hidden;border:1px solid rgba(76,125,255,.28);border-radius:var(--radius);background:linear-gradient(135deg,rgba(16,25,47,.96),rgba(8,13,26,.96));box-shadow:var(--shadow);padding:24px}
  .brand:after{content:"";position:absolute;right:-90px;top:-90px;width:220px;height:220px;border-radius:50%;background:rgba(37,214,255,.12)}
  h1{margin:0;font-size:clamp(28px,4vw,48px);letter-spacing:.08em;line-height:1;font-weight:900}
  .subtitle{margin-top:10px;color:var(--muted);font-size:14px}.ssid{color:var(--cyan);font-weight:800}
  .quick{display:grid;grid-template-columns:1fr 1fr;gap:12px}.qcard{border:1px solid var(--line);border-radius:18px;background:rgba(16,25,47,.8);padding:16px;min-height:88px}
  .qtitle{font-size:12px;color:var(--muted);text-transform:uppercase;letter-spacing:.08em}.qval{margin-top:8px;font-size:20px;font-weight:800;overflow-wrap:anywhere}
  .chiprow{display:flex;flex-wrap:wrap;gap:8px;margin-top:18px}.chip{border:1px solid var(--line2);border-radius:999px;padding:8px 11px;background:rgba(255,255,255,.035);color:var(--muted);font-size:12px}.chip.ok{color:var(--green);border-color:rgba(49,217,131,.38)}.chip.warn{color:var(--yellow);border-color:rgba(255,209,102,.4)}.chip.danger{color:var(--red);border-color:rgba(255,77,94,.45)}
  .section{border:1px solid rgba(51,72,109,.75);border-radius:var(--radius);background:linear-gradient(180deg,rgba(16,25,47,.92),rgba(10,15,30,.92));box-shadow:var(--shadow);padding:18px;margin-top:16px}
  .sectionHead{display:flex;align-items:flex-start;justify-content:space-between;gap:14px;margin-bottom:14px}.sectionHead h2{margin:0;font-size:18px}.hint{color:var(--muted);font-size:12px;margin-top:4px}
  .metrics{display:grid;grid-template-columns:repeat(3,1fr);gap:14px}.metric{position:relative;overflow:hidden;border:1px solid var(--line);border-radius:22px;background:linear-gradient(180deg,var(--panel2),var(--panel));padding:18px;min-height:150px;transition:.2s ease}
  .metric:before{content:"";position:absolute;inset:0 0 auto 0;height:4px;background:var(--accent,var(--blue))}.metric .label{color:var(--muted);font-size:13px;font-weight:700;letter-spacing:.08em;text-transform:uppercase}.metric .value{font-size:clamp(42px,7vw,70px);line-height:.95;font-weight:900;margin-top:16px}.metric .unit{margin-left:4px;color:var(--muted);font-size:15px}.metric .range{position:absolute;left:18px;right:18px;bottom:14px;color:var(--muted);font-size:12px}.metric.danger{border-color:rgba(255,77,94,.85);box-shadow:0 0 0 1px rgba(255,77,94,.2),0 0 28px rgba(255,77,94,.18)}.metric.danger:before{background:var(--red)}.metric.danger .value,.metric.danger .label{color:var(--red)}
  .statusBox{display:grid;grid-template-columns:1.1fr .9fr;gap:14px}.statusMain{border-radius:20px;border:1px solid var(--line);background:rgba(255,255,255,.035);padding:18px}.bigStatus{font-size:28px;font-weight:900}.bigStatus.danger{color:var(--red)}.bigStatus.ok{color:var(--green)}.bigStatus.warn{color:var(--yellow)}
  .miniGrid{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}.mini{border:1px solid var(--line);border-radius:16px;background:rgba(255,255,255,.035);padding:12px}.mini b{display:block;font-size:18px;margin-top:4px}.mini span{font-size:12px;color:var(--muted)}
  .settings{display:grid;grid-template-columns:repeat(3,1fr);gap:14px}.setCard{border:1px solid var(--line);border-radius:18px;background:rgba(255,255,255,.035);padding:14px}.setCard h3{margin:0 0 12px;font-size:14px;color:var(--cyan);letter-spacing:.08em}.pair{display:grid;grid-template-columns:1fr 1fr;gap:10px}.field label{display:block;font-size:11px;color:var(--muted);margin-bottom:6px;text-transform:uppercase;letter-spacing:.08em}input,select{width:100%;background:#080d1b;color:var(--text);border:1px solid var(--line2);border-radius:12px;padding:12px;font-size:15px;outline:none}input:focus,select:focus{border-color:var(--cyan);box-shadow:0 0 0 3px rgba(37,214,255,.12)}.fullBtn{width:100%;justify-content:center}.smallHint{font-size:11px;margin-top:8px}
  .actions{display:flex;flex-wrap:wrap;gap:10px}button,.btn{border:0;border-radius:13px;padding:11px 14px;background:linear-gradient(135deg,var(--blue),#6f9aff);color:#fff;font-weight:900;text-decoration:none;cursor:pointer}button.secondary,.btn.secondary{background:#24314f;color:#d9e5ff}.btn.danger,button.danger{background:linear-gradient(135deg,#ff4057,#ff6b7a)}
  .tableWrap{overflow:auto;border:1px solid var(--line);border-radius:16px;max-height:420px;background:#070b16}table{width:100%;border-collapse:collapse;min-width:860px}th,td{padding:11px 12px;border-bottom:1px solid rgba(51,72,109,.55);text-align:left;font-size:13px}th{position:sticky;top:0;background:#0f1830;color:var(--cyan);z-index:1}tr:hover td{background:rgba(76,125,255,.08)}tr.alarmRow td{background:rgba(255,77,94,.12);color:#ffd8de}.empty{padding:18px;color:var(--muted)}
  .footer{color:var(--muted);font-size:12px;text-align:center;margin-top:18px}.toast{position:fixed;right:16px;bottom:16px;padding:12px 14px;border-radius:14px;background:#111c35;border:1px solid var(--line2);box-shadow:var(--shadow);opacity:0;transform:translateY(12px);transition:.2s}.toast.show{opacity:1;transform:translateY(0)}
  @media(max-width:850px){.hero,.statusBox{grid-template-columns:1fr}.metrics,.settings{grid-template-columns:1fr}.quick,.miniGrid{grid-template-columns:1fr} .section{padding:14px}.sectionHead{flex-direction:column}.actions{width:100%}button,.btn{flex:1;text-align:center}.metric{min-height:132px}}
</style>
</head>
<body>
<div class="shell">
  <div class="hero">
    <div class="brand">
      <h1>BRACELET MONITOR</h1>
      <div class="subtitle">Dashboard monitoring HR, SpO2, temperatur tubuh, alarm, dan log flash memory.</div>
      <div class="chiprow">
        <div class="chip" id="chipWifi">WiFi: CHECKING</div>
        <div class="chip" id="chipMode">MODE: --</div>
        <div class="chip" id="chipAlarm">ALARM: --</div>
        <div class="chip" id="chipFS">FLASH: --</div>
      </div>
    </div>
    <div class="quick">
      <div class="qcard"><div class="qtitle">Alamat Browser</div><div class="qval" id="ipText">OFFLINE</div></div>
      <div class="qcard"><div class="qtitle">Hotspot Lokal</div><div class="qval"><span class="ssid">BRACELET</span><br><span style="color:var(--muted);font-size:13px">pass: bracelet</span></div></div>
      <div class="qcard"><div class="qtitle">Uptime</div><div class="qval" id="uptimeText">--</div></div>
      <div class="qcard"><div class="qtitle">RSSI</div><div class="qval" id="rssiText">-- dBm</div></div>
    </div>
  </div>

  <section class="section">
    <div class="sectionHead"><div><h2>Live Monitoring</h2><div class="hint">Nilai akan berubah merah jika melewati batas alarm.</div></div></div>
    <div class="metrics">
      <div class="metric" id="cardHR" style="--accent:var(--cyan)"><div class="label">Heart Rate</div><div><span class="value" id="hr">--</span><span class="unit">bpm</span></div><div class="range" id="hrRange">LOW -- | HIGH --</div></div>
      <div class="metric" id="cardSpO2" style="--accent:var(--green)"><div class="label">SpO2</div><div><span class="value" id="spo2">--</span><span class="unit">%</span></div><div class="range" id="spo2Range">LOW --</div></div>
      <div class="metric" id="cardTemp" style="--accent:#b56cff"><div class="label">Temperature</div><div><span class="value" id="temp">--.-</span><span class="unit">°C</span></div><div class="range" id="tempRange">LOW -- | HIGH --</div></div>
    </div>
  </section>

  <section class="section">
    <div class="statusBox">
      <div class="statusMain"><div class="hint">Status Sistem</div><div class="bigStatus" id="status">READING</div><div class="hint" id="detail">-</div></div>
      <div class="miniGrid">
        <div class="mini"><span>Battery</span><b id="batteryText">--%</b></div>
        <div class="mini"><span>Mode</span><b id="modeText">--</b></div>
        <div class="mini"><span>Sensor</span><b id="sensorText">--</b></div>
        <div class="mini"><span>Muted</span><b id="muteText">--</b></div>
      </div>
    </div>
  </section>

  <section class="section">
    <div class="sectionHead"><div><h2>Parameter Setting Alarm</h2><div class="hint">Batas alarm dapat diubah dari browser. SpO2 hanya menggunakan batas LOW. Nilai disimpan ke flash Preferences.</div></div><div class="actions"><button onclick="saveSettings()">SAVE SETTING</button><button class="secondary" onclick="loadSettings()">REFRESH</button></div></div>
    <form id="setForm" class="settings">
      <div class="setCard"><h3>HR / BPM</h3><div class="pair"><div class="field"><label>Low</label><input name="hr_low" type="number" min="30" max="219"></div><div class="field"><label>High</label><input name="hr_high" type="number" min="31" max="220"></div></div></div>
      <div class="setCard"><h3>SpO2 / %</h3><div class="field"><label>Low</label><input name="spo2_low" type="number" min="70" max="99"></div><div class="hint smallHint">SpO2 hanya memicu alarm jika nilai berada di bawah batas LOW.</div></div>
      <div class="setCard"><h3>Temperature / °C</h3><div class="pair"><div class="field"><label>Low</label><input name="temp_low" type="number" step="0.1" min="25" max="44.9"></div><div class="field"><label>High</label><input name="temp_high" type="number" step="0.1" min="25.1" max="45"></div></div><div class="field" style="margin-top:10px"><label>Offset Koreksi</label><input name="temp_offset" type="number" step="0.1" min="-5" max="5"></div><div class="hint smallHint">Rumus: suhu tampil = suhu DS18B20 + offset. Gunakan nilai negatif jika sensor terbaca terlalu panas.</div></div>
      <div class="setCard"><h3>Mode Operasi</h3><div class="field"><label>Sensor Mode</label><select name="demo"><option value="1">D</option><option value="0">R</option></select></div><div class="field" style="margin-top:10px"><label>WiFi Mode</label><select name="wifi_enable"><option value="0">OFF - Offline</option><option value="1">ON - Web Monitor</option></select></div><div class="hint smallHint">WiFi default OFF. Aktifkan ON hanya jika alat akan dipantau melalui browser/jaringan.</div></div>
      <div class="setCard"><h3>Log Storage</h3><div class="field"><label>Flash Log</label><button type="button" class="danger fullBtn" onclick="clearLogs()">CLEAR LOG</button></div><div class="hint smallHint">Menghapus semua data log CSV di flash dan membuat header baru.</div></div>
    </form>
  </section>

  <section class="section">
    <div class="sectionHead"><div><h2>Log Flash Memory</h2><div class="hint">Data log ditampilkan sebagai tabel. Baris merah berarti alarm aktif saat data disimpan.</div></div><div class="actions"><button class="secondary" onclick="loadLogs()">REFRESH LOG</button><a class="btn secondary" href="/api/download">DOWNLOAD CSV</a><a class="btn secondary" href="/print" target="_blank">EXPORT PDF</a><button class="danger" onclick="clearLogs()">CLEAR LOG</button></div></div>
    <div class="tableWrap"><table id="logTable"><thead><tr><th>No</th><th>Uptime</th><th>Mode</th><th>HR</th><th>SpO2</th><th>Temp</th><th>Battery V</th><th>Battery %</th><th>Alarm</th><th>Status</th></tr></thead><tbody><tr><td colspan="10" class="empty">Loading log...</td></tr></tbody></table></div>
  </section>
  <div class="footer">BRACELET MONITOR · T-QT 4MB · WEB LOG · CSV/PDF</div>
</div>
<div class="toast" id="toast">Saved</div>
<script>
const $=id=>document.getElementById(id);
let lastSettings={};
function setClass(el,base,on){el.className=base+(on?' danger':'')}
function chip(el,text,state){el.textContent=text;el.className='chip '+(state||'')}
function toast(msg){const t=$('toast');t.textContent=msg;t.classList.add('show');setTimeout(()=>t.classList.remove('show'),1700)}
function fmtTime(s){s=Number(s||0);const h=Math.floor(s/3600),m=Math.floor((s%3600)/60),sec=s%60;return `${h}h ${m}m ${sec}s`}
async function live(){
  try{
    const d=await (await fetch('/api/live',{cache:'no-store'})).json();
    $('hr').textContent=d.hr||'--'; $('spo2').textContent=d.spo2||'--'; $('temp').textContent=d.temp>-50?Number(d.temp).toFixed(1):'--.-';
    setClass($('cardHR'),'metric',d.hr_alarm); setClass($('cardSpO2'),'metric',d.spo2_alarm); setClass($('cardTemp'),'metric',d.temp_alarm);
    $('hrRange').textContent=`LOW ${d.limit_hr_low} | HIGH ${d.limit_hr_high}`;
    $('spo2Range').textContent=`LOW ${d.limit_spo2_low}`;
    $('tempRange').textContent=`LOW ${Number(d.limit_temp_low).toFixed(1)} | HIGH ${Number(d.limit_temp_high).toFixed(1)} | OFFSET ${Number(d.temp_offset).toFixed(1)}`;
    $('status').textContent=d.status; $('status').className='bigStatus '+(d.alarm?'danger':'ok');
    $('detail').textContent=`WiFi ${d.wifi_status} · Flash ${d.fs_ready?'OK':'ERROR'} · ${d.ip}`;
    $('batteryText').textContent=`${d.battery_pct}% / ${Number(d.battery_v).toFixed(2)}V${d.power_full?' / PWR':''}`; $('batteryText').style.color=d.battery_low?'var(--red)':''; $('modeText').textContent=d.mode;
    $('sensorText').textContent=d.sensor_ready?'READY':'NOT READY'; $('muteText').textContent=d.muted?'YES':'NO';
    $('ipText').textContent=d.wifi_connected?`http://${d.ip}`:'OFFLINE'; $('uptimeText').textContent=fmtTime(d.uptime_s); $('rssiText').textContent=d.wifi_connected?`${d.wifi_rssi} dBm`:'-- dBm';
    chip($('chipWifi'),`WiFi: ${d.wifi_status}`,d.wifi_connected?'ok':(d.wifi_status==='CONNECTING'?'warn':''));
    chip($('chipMode'),`MODE: ${d.mode}`,d.mode==='D'?'warn':'ok'); chip($('chipAlarm'),`ALARM: ${d.alarm?'ACTIVE':'NORMAL'}`,d.alarm?'danger':'ok'); chip($('chipFS'),`FLASH: ${d.fs_ready?'OK':'ERROR'}`,d.fs_ready?'ok':'danger');
  }catch(e){$('status').textContent='WEB CONNECTION ERROR';$('status').className='bigStatus danger';}
}
async function loadSettings(){
  const s=await (await fetch('/api/settings',{cache:'no-store'})).json(); lastSettings=s;
  const f=$('setForm'); f.hr_low.value=s.hr_low; f.hr_high.value=s.hr_high; f.spo2_low.value=s.spo2_low; f.temp_low.value=s.temp_low; f.temp_high.value=s.temp_high; f.temp_offset.value=s.temp_offset; f.demo.value=s.demo?1:0; f.wifi_enable.value=s.wifi_enable?1:0;
}
async function saveSettings(){
  const f=$('setForm'); const fd=new FormData(f);
  if(Number(fd.get('hr_low'))>=Number(fd.get('hr_high'))) return toast('HR LOW harus lebih kecil dari HIGH');
  if(Number(fd.get('temp_low'))>=Number(fd.get('temp_high'))) return toast('TEMP LOW harus lebih kecil dari HIGH');
  await fetch('/api/settings',{method:'POST',body:new URLSearchParams(fd)}); await loadSettings(); await live(); toast('Setting tersimpan');
}
function csvSplit(line){let out=[],cur='',q=false;for(let i=0;i<line.length;i++){const c=line[i];if(c==='"'){q=!q;continue}if(c===','&&!q){out.push(cur);cur='';continue}cur+=c}out.push(cur);return out}
function renderLogs(csv){
  const tb=$('logTable').querySelector('tbody'); const lines=(csv||'').trim().split(/\r?\n/).filter(Boolean); tb.innerHTML='';
  if(lines.length<=1){tb.innerHTML='<tr><td colspan="10" class="empty">Log masih kosong.</td></tr>';return}
  lines.slice(1).reverse().forEach(line=>{const c=csvSplit(line); const tr=document.createElement('tr'); if(c[8]==='1'||String(c[9]||'').includes('ALARM'))tr.className='alarmRow';
    const cells=[c[0],fmtTime(c[1]),c[2],c[3]+' bpm',c[4]+' %',c[5]+' °C',c[6]+' V',c[7]+' %',c[8]==='1'?'ACTIVE':'NORMAL',c[9]||''];
    cells.forEach(v=>{const td=document.createElement('td');td.textContent=v;tr.appendChild(td)}); tb.appendChild(tr);
  });
}
async function loadLogs(){try{renderLogs(await (await fetch('/api/logs',{cache:'no-store'})).text())}catch(e){$('logTable').querySelector('tbody').innerHTML='<tr><td colspan="10" class="empty">Gagal membaca log.</td></tr>'}}
async function clearLogs(){if(!confirm('Hapus semua log flash?'))return; await fetch('/api/clear',{method:'POST'}); await loadLogs(); toast('Log dihapus')}
setInterval(live,1000); setInterval(loadLogs,60000); live(); loadSettings(); loadLogs();
</script>
</body>
</html>
)HTML";

const char PRINT_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="id">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>BRACELET MONITOR LOG REPORT</title>
<style>
  body{font-family:Arial,Helvetica,sans-serif;margin:24px;color:#111;background:#fff}
  .top{display:flex;justify-content:space-between;align-items:flex-start;border-bottom:3px solid #111;padding-bottom:12px;margin-bottom:16px}
  h1{margin:0;font-size:24px;letter-spacing:.08em}.meta{font-size:12px;line-height:1.6;text-align:right;color:#444}
  .actions{margin:14px 0 18px}.btn{display:inline-block;border:1px solid #111;border-radius:8px;padding:9px 12px;background:#111;color:#fff;text-decoration:none;font-weight:700;cursor:pointer}.btn.secondary{background:#fff;color:#111}
  table{border-collapse:collapse;width:100%;font-size:11px}th,td{border:1px solid #ccc;padding:6px;text-align:left}th{background:#111;color:#fff}.alarm{background:#ffe8eb;color:#b00020;font-weight:700}.muted{color:#777}.empty{text-align:center;color:#777;padding:18px}.note{font-size:11px;color:#555;margin-top:12px}
  @page{size:A4 landscape;margin:10mm}@media print{body{margin:0}.actions{display:none}table{font-size:9px}th,td{padding:4px}.top{margin-bottom:10px}}
</style>
</head>
<body>
<div class="top"><div><h1>BRACELET MONITOR</h1><div class="muted">Log Report</div></div><div class="meta"><div id="created">Generated: -</div><div id="source">Source: WEB</div></div></div>
<div class="actions"><button class="btn" onclick="window.print()">SAVE / PRINT PDF</button> <a class="btn secondary" href="/">BACK DASHBOARD</a> <a class="btn secondary" href="/api/download">DOWNLOAD CSV</a></div>
<table id="tbl"><thead><tr><th>No</th><th>Uptime</th><th>Mode</th><th>HR</th><th>SpO2</th><th>Temp</th><th>Battery V</th><th>Battery %</th><th>Alarm</th><th>Status</th></tr></thead><tbody><tr><td colspan="10" class="empty">Loading log...</td></tr></tbody></table>
<div class="note">PDF dibuat melalui fitur Print/Save as PDF pada browser. Data bersumber dari log CSV yang tersimpan di flash memory alat.</div>
<script>
const $=id=>document.getElementById(id);
function fmtTime(s){s=Number(s||0);const h=Math.floor(s/3600),m=Math.floor((s%3600)/60),sec=s%60;return `${h}h ${m}m ${sec}s`}
function csvSplit(line){let out=[],cur='',q=false;for(let i=0;i<line.length;i++){const c=line[i];if(c==='"'){q=!q;continue}if(c===','&&!q){out.push(cur);cur='';continue}cur+=c}out.push(cur);return out}
async function load(){
  $('created').textContent='Generated: '+new Date().toLocaleString();
  try{
    const csv=await (await fetch('/api/logs',{cache:'no-store'})).text();
    const lines=(csv||'').trim().split(/\r?\n/).filter(Boolean); const tb=$('tbl').querySelector('tbody'); tb.innerHTML='';
    if(lines.length<=1){tb.innerHTML='<tr><td colspan="10" class="empty">Log masih kosong.</td></tr>';return}
    lines.slice(1).forEach(line=>{const c=csvSplit(line);const tr=document.createElement('tr');if(c[8]==='1'||String(c[9]||'').includes('ALARM'))tr.className='alarm';
      const cells=[c[0],fmtTime(c[1]),c[2],c[3]+' bpm',c[4]+' %',c[5]+' °C',c[6]+' V',c[7]+' %',c[8]==='1'?'ACTIVE':'NORMAL',c[9]||''];
      cells.forEach(v=>{const td=document.createElement('td');td.textContent=v;tr.appendChild(td)});tb.appendChild(tr);
    });
  }catch(e){$('tbl').querySelector('tbody').innerHTML='<tr><td colspan="10" class="empty">Gagal membaca log.</td></tr>'}
}
load();
</script>
</body>
</html>
)HTML";


void handleRoot()
{
  server.send_P(200, "text/html", INDEX_HTML);
}

void handleLiveApi()
{
  server.send(200, "application/json", buildLiveJson());
}

void handleLogsApi()
{
  server.send(200, "text/plain", getLogTail(60));
}

void handleDownloadLog()
{
  if (!fsReady || !LittleFS.exists(LOG_FILE_PATH))
  {
    server.send(404, "text/plain", "log tidak tersedia");
    return;
  }

  fs::File f = LittleFS.open(LOG_FILE_PATH, "r");
  if (!f)
  {
    server.send(500, "text/plain", "gagal membuka log");
    return;
  }

  server.sendHeader("Content-Disposition", "attachment; filename=bracelet_monitor_log.csv");
  server.streamFile(f, "text/csv");
  f.close();
}

void handlePrintLog()
{
  server.send_P(200, "text/html", PRINT_HTML);
}

void handleClearLog()
{
  clearLogFile();
  server.send(200, "text/plain", "log cleared");
}

void handleSettingsApi()
{
  if (server.method() == HTTP_POST)
  {
    if (server.hasArg("hr_low")) low_hr = constrain(server.arg("hr_low").toInt(), 30, 219);
    if (server.hasArg("hr_high")) high_hr = constrain(server.arg("hr_high").toInt(), low_hr + 1, 220);
    if (server.hasArg("spo2_low")) low_spo2 = constrain(server.arg("spo2_low").toInt(), 70, 99);
    if (server.hasArg("temp_low")) low_temp = clampFloat(server.arg("temp_low").toFloat(), 25.0, 44.9);
    if (server.hasArg("temp_high")) high_temp = clampFloat(server.arg("temp_high").toFloat(), low_temp + 0.1, 45.0);
    if (server.hasArg("temp_offset")) tempOffsetC = clampFloat(server.arg("temp_offset").toFloat(), -5.0, 5.0);

    // Validasi ulang relasi LOW < HIGH untuk parameter yang memiliki batas atas.
    if (low_hr >= high_hr) low_hr = high_hr - 1;
    low_spo2 = constrain(low_spo2, 70, 99);
    if (low_temp >= high_temp) low_temp = high_temp - 0.1;

    if (server.hasArg("demo"))
    {
      bool nextDemo = server.arg("demo") == "1";
      setDemoMode(nextDemo);
    }

    if (server.hasArg("wifi_enable"))
    {
      // Jika dimatikan dari web, koneksi akan diputus setelah response terkirim.
      wifiEnabled = server.arg("wifi_enable") == "1";
    }

    saveSettings();
    settingDirty = false;
    savedBannerUntil = millis() + 900;
    markUiDirty();
  }

  server.send(200, "application/json", buildSettingsJson());

  // Terapkan perubahan WiFi setelah response dikirim agar browser sempat menerima jawaban.
  if (!wifiEnabled)
  {
    delay(50);
    updateWiFiManager(true);
  }
  else if (!webReady && wifiRunState != WIFI_RUN_CONNECTING)
  {
    startWiFiAttempt();
  }
}

void handleNotFound()
{
  server.send(404, "text/plain", "Not found");
}

void configureWebRoutes()
{
#if WEB_MONITOR_ENABLE
  if (webRoutesConfigured) return;

  server.on("/", HTTP_GET, handleRoot);
  server.on("/api/live", HTTP_GET, handleLiveApi);
  server.on("/api/logs", HTTP_GET, handleLogsApi);
  server.on("/api/download", HTTP_GET, handleDownloadLog);
  server.on("/print", HTTP_GET, handlePrintLog);
  server.on("/api/clear", HTTP_POST, handleClearLog);
  server.on("/api/settings", HTTP_GET, handleSettingsApi);
  server.on("/api/settings", HTTP_POST, handleSettingsApi);
  server.onNotFound(handleNotFound);

  webRoutesConfigured = true;
#endif
}

void startWebServerIfNeeded()
{
#if WEB_MONITOR_ENABLE
  if (!webRoutesConfigured) configureWebRoutes();
  if (!webServerStarted)
  {
    server.begin();
    webServerStarted = true;
    Serial.println("HTTP server started");
  }
#endif
}

String wifiStatusName()
{
  if (!wifiEnabled) return "OFF";
  if (webReady) return "CONNECTED";
  if (wifiRunState == WIFI_RUN_CONNECTING) return "CONNECTING";
  return "OFFLINE";
}

String wifiDisplayText()
{
  if (!wifiEnabled) return "WiFi:OFF";
  if (webReady) return "IP:" + webIP.toString();
  if (wifiRunState == WIFI_RUN_CONNECTING) return "WiFi:CONNECT";
  return "WiFi:OFFLINE";
}

void startWiFiAttempt()
{
#if WEB_MONITOR_ENABLE
  if (!wifiEnabled)
  {
    wifiRunState = WIFI_RUN_OFFLINE;
    webReady = false;
    webIP = IPAddress(0, 0, 0, 0);
    WiFi.disconnect(true, false);
    WiFi.mode(WIFI_OFF);
    markUiDirty();
    return;
  }

  wifiRunState = WIFI_RUN_CONNECTING;
  webReady = false;
  webIP = IPAddress(0, 0, 0, 0);
  wifiAttemptStartMs = millis();
  lastWifiAttemptMs = millis();

  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.disconnect(false, false);
  delay(20);
  WiFi.begin(WIFI_STA_SSID, WIFI_STA_PASS);

  Serial.printf("WiFi connect attempt to SSID: %s\n", WIFI_STA_SSID);
  markUiDirty();
#endif
}

void updateWiFiManager(bool force)
{
#if WEB_MONITOR_ENABLE
  unsigned long now = millis();

  if (!wifiEnabled)
  {
    if (webReady || wifiRunState != WIFI_RUN_OFFLINE || WiFi.getMode() != WIFI_OFF)
    {
      webReady = false;
      webIP = IPAddress(0, 0, 0, 0);
      wifiRunState = WIFI_RUN_OFFLINE;
      WiFi.disconnect(true, false);
      WiFi.mode(WIFI_OFF);
      markUiDirty();
    }
    return;
  }

  if (!force && now - lastWifiStatusMs < 1000) return;
  lastWifiStatusMs = now;

  wl_status_t st = WiFi.status();

  if (st == WL_CONNECTED)
  {
    IPAddress currentIp = WiFi.localIP();
    if (!webReady || currentIp != webIP)
    {
      webReady = true;
      webIP = currentIp;
      wifiRunState = WIFI_RUN_CONNECTED;
      startWebServerIfNeeded();
      Serial.printf("WiFi connected. SSID: %s, IP: %s, RSSI: %d dBm\n",
                    WIFI_STA_SSID, webIP.toString().c_str(), WiFi.RSSI());
      markUiDirty();
    }
    return;
  }

  if (webReady || wifiRunState == WIFI_RUN_CONNECTED)
  {
    Serial.println("WiFi disconnected. Device continues offline.");
    webReady = false;
    webIP = IPAddress(0, 0, 0, 0);
    wifiRunState = WIFI_RUN_OFFLINE;
    lastWifiAttemptMs = now;
    markUiDirty();
  }

  if (wifiRunState == WIFI_RUN_CONNECTING)
  {
    if (now - wifiAttemptStartMs >= WIFI_CONNECT_TIMEOUT_MS)
    {
      WiFi.disconnect(false, false);
      wifiRunState = WIFI_RUN_OFFLINE;
      webReady = false;
      webIP = IPAddress(0, 0, 0, 0);
      lastWifiAttemptMs = now;
      Serial.println("WiFi hotspot not available. Offline mode active.");
      markUiDirty();
    }
    return;
  }

  if (force || now - lastWifiAttemptMs >= WIFI_RETRY_INTERVAL_MS)
  {
    startWiFiAttempt();
  }
#endif
}

void handleWebClients()
{
#if WEB_MONITOR_ENABLE
  updateWiFiManager(false);
  if (webReady && webServerStarted) server.handleClient();
#endif
}

// =====================================================
// SETUP
// =====================================================
void setup()
{
  Serial.begin(115200);
  delay(1000);

  pinMode(PIN_LCD_BL, OUTPUT);
  pinMode(PIN_BTN_L, INPUT_PULLUP);
  pinMode(PIN_BTN_R, INPUT_PULLUP);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);


    adcAttachPin(4);

    analogReadResolution(12);
    analogSetPinAttenuation(PIN_BAT_VOLT, ADC_11db);

    Serial.printf("RAW=%d\n", analogRead(PIN_BAT_VOLT));
    Serial.printf("mV =%d\n", analogReadMilliVolts(PIN_BAT_VOLT));

  setBacklightOn();
  
  prefs.begin("gelang", false);
  loadSettings();
  tft.init();
  //tft.setRotation(DISPLAY_ROTATION);
  tft.fillScreen(TFT_BLACK);
  
  //displayRotation = prefs.getInt("rotation", DISPLAY_ROTATION);

  tft.setRotation(displayRotation);
  tft.setTextWrap(false);
  tft.fillScreen(TFT_BLACK);

  spr.setColorDepth(16);
  spr.createSprite(SCR_W, SCR_H);
  spr.setTextWrap(false);

  renderBootScreen("BOOT DISPLAY", 8, C_CYAN);
  delay(180);

  renderBootScreen("LOAD SETTINGS", 20, C_CYAN);
  delay(180);

  initFlashLog();
  renderBootScreen(fsReady ? "FLASH LOG READY" : "FLASH LOG ERR", 34, fsReady ? C_OK : C_ALARM);
  delay(180);

  randomSeed((uint32_t)esp_random());

  lastBatteryMs = millis() - 1000;
  updateBattery();
  renderBootScreen("CHECK BATTERY", 46, C_CYAN);
  delay(180);

  tempSensor.begin();
  tempSensor.setResolution(10);
  tempSensor.setWaitForConversion(false);
  renderBootScreen("INIT TEMP SENSOR", 60, C_PURPLE);
  delay(180);

  if (!demoMode)
  {
    renderBootScreen("INIT MAX30102", 72, C_CYAN);
    sensorReady = initOpticalSensor();
    sensorError = !sensorReady;

    if (sensorReady) renderBootScreen("MAX30102 READY", 88, C_OK);
    else renderBootScreen("MAX30102 ERROR", 88, C_ALARM);
    delay(350);
  }
  else
  {
    sensorReady = false;
    sensorError = false;
    renderBootScreen("MODE D ACTIVE", 88, C_YELLOW);
    delay(350);
  }

  if (wifiEnabled)
  {
    renderBootScreen("CONNECT WIFI", 94, C_BLUE);
    startWiFiAttempt();
    for (uint8_t i = 0; i < 8; i++)
    {
      updateWiFiManager(true);
      if (webReady) break;
      delay(500);
    }
    updateWiFiManager(true);
    renderBootScreen(webReady ? webIP.toString().c_str() : "WIFI OFFLINE", 96, webReady ? C_OK : C_WARN);
    delay(650);
  }
  else
  {
    WiFi.disconnect(true, false);
    WiFi.mode(WIFI_OFF);
    wifiRunState = WIFI_RUN_OFFLINE;
    webReady = false;
    webIP = IPAddress(0, 0, 0, 0);
    renderBootScreen("WIFI MODE OFF", 96, C_WARN);
    delay(450);
  }

  renderBootScreen("READY", 100, C_OK);
  delay(350);

  lastInteractionMs = millis();
  uiDirty = true;

  //xTaskCreatePinnedToCore(sensorTask, "SensorTask", 14000, NULL, 3, NULL, 0);
  //xTaskCreatePinnedToCore(displayTask, "DisplayTask", 9000, NULL, 1, NULL, 1);

  xTaskCreatePinnedToCore(
      sensorTask,
      "SensorTask",
      12000,
      NULL,
      5,
      NULL,
      0
  );

  xTaskCreatePinnedToCore(
      displayTask,
      "DisplayTask",
      10000,
      NULL,
      1,
      NULL,
      1
  );
  Serial.println(ARDUINO_BOARD);
  Serial.println(ESP.getChipModel());
  Serial.println(ESP.getFlashChipSize());


  beep(2000, 70);
}

// =====================================================
// LOOP
// =====================================================
void loop()
{
  updateBattery();

  if (demoMode)
  {
    updateDemoValues();
  }
  else
  {
    updateTemperatureAsync();
  }

  updateAlarmState();
  appendLogIfNeeded();
  handleWebClients();
  delay(5);
  
}
