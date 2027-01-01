#include <PubSubClient.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <TinyGPS++.h>
#include "osm_map.h"
#include "tft_display.h"
#include "https_request_lock.h"
#include <time.h>
#include <atomic>
#include <cmath>
#include <cctype>
#include <cstring>
#include <cstdlib>
#include <string>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp_heap_caps.h>
#include <esp_system.h>
#include <esp_bt.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"
SET_LOOP_TASK_STACK_SIZE(12288);

extern const uint8_t rootca_crt_bundle_start[]
    asm("_binary_data_cert_x509_crt_bundle_bin_start");





#ifndef WIFI_TEST_MODE
#define WIFI_TEST_MODE 0
#endif

#if __has_include("secrets.h")
#include "secrets.h"
#endif

#ifndef SMART_FALL_WIFI_SSID
#define SMART_FALL_WIFI_SSID ""
#endif

#ifndef SMART_FALL_WIFI_PASSWORD
#define SMART_FALL_WIFI_PASSWORD ""
#endif

#ifndef SMART_FALL_AIO_USERNAME
#define SMART_FALL_AIO_USERNAME ""
#endif

#ifndef SMART_FALL_AIO_KEY
#define SMART_FALL_AIO_KEY ""
#endif

static constexpr char AIO_HOST[] = "io.adafruit.com";
static constexpr uint16_t AIO_PORT = 1883;
static constexpr unsigned long AIO_PUBLISH_INTERVAL_MS = 15000;
static constexpr unsigned long AIO_RETRY_INTERVAL_MS = 5000;
static constexpr unsigned long WEATHER_REFRESH_INTERVAL_MS = 600000;
static constexpr unsigned long WEATHER_RETRY_INTERVAL_MS = 15000;
static constexpr unsigned long WEATHER_TASK_RETRY_INTERVAL_MS = 5000;
static constexpr unsigned long WEATHER_HTTP_TIMEOUT_MS = 8000;
static constexpr unsigned long WEATHER_BLE_PAUSE_TIMEOUT_MS = 3000;
static constexpr size_t WEATHER_MAX_RESPONSE_BYTES = 2304;
static constexpr unsigned long MPU_RETRY_INTERVAL_MS = 5000;
static constexpr uint8_t MPU_READ_FAILURE_LIMIT = 3;
// mbedTLS needs two 16 KiB record buffers plus setup headroom.
static constexpr size_t WEATHER_TLS_MIN_BLOCK_BYTES = 33 * 1024;
static constexpr unsigned long WIFI_STARTUP_HOME_DELAY_MS = 3000;
static constexpr uint8_t BLE_LOG_CHUNK_SIZE = 20;
static constexpr uint8_t BLE_LOG_QUEUE_DEPTH = 32;
using OledScene = TftDisplay::DisplayScene;
using TftDisplay::DISPLAY_FRAME_INTERVAL_MS;
using TftDisplay::DISPLAY_TRANSIENT_SCENE_MS;
using TftDisplay::GPS_FIX_PROGRESS_MS;
using TftDisplay::SPLASH_WALK_IN_MS;
using TftDisplay::SPLASH_WALK_IN_PLACE_MS;
using TftDisplay::SPLASH_WALK_OUT_MS;
static constexpr char BLE_DEVICE_NAME[] = "ESP32_Fall_Monitor";
static constexpr char BLE_SERVICE_UUID[] = "8fafc201-1fb5-459e-8fcc-c5c9c331914b";
static constexpr char BLE_DATA_UUID[] = "8fafc202-1fb5-459e-8fcc-c5c9c331914b";
static constexpr char BLE_COMMAND_UUID[] = "8fafc203-1fb5-459e-8fcc-c5c9c331914b";
static constexpr char BLE_LOG_UUID[]     = "8fafc204-1fb5-459e-8fcc-c5c9c331914b";
static constexpr float STANDARD_GRAVITY = 9.80665f;
static constexpr float FALL_IMPACT_G = 3.5f;
static constexpr uint8_t FALL_IMPACT_CONFIRM_SAMPLES = 3;
static constexpr unsigned long BLE_UPDATE_INTERVAL_MS = 100;
static constexpr unsigned long MPU_SAMPLE_INTERVAL_MS = 20;
static constexpr uint8_t MOTION_WINDOW_SAMPLES = 50;
static constexpr float MOTION_WALK_STD_MIN_G = 0.2f;
static constexpr float MOTION_UNSTEADY_STD_MIN_G = 0.5f;
static constexpr float MOTION_RUN_STD_MIN_G = 0.8f;
static constexpr float MOTION_UNSTEADY_GYRO_RMS_MIN_DPS = 45.0f;
static constexpr float MOTION_FALL_DELTA_PITCH_MIN_DEG = 60.0f;
static constexpr float MOTION_FALL_PEAK_TO_PEAK_MIN_G = 1.5f;
static constexpr uint32_t MOTION_BLE_CAPTURE_DURATION_MS = 10000;
static constexpr uint8_t OLED_SDA_PIN = 21;
static constexpr uint8_t OLED_SCL_PIN = 22;
static constexpr uint8_t MPU_SDA_PIN = 5;
static constexpr uint8_t MPU_SCL_PIN = 4;
static constexpr uint8_t LED_A_PIN = 25;
static constexpr uint8_t LED_B_PIN = 33;
static constexpr uint8_t BUZZER_PIN = 26;
static constexpr uint8_t CLEAR_BUTTON_PIN = 32;

static const char AIO_ROOT_CA[] =
    "-----BEGIN CERTIFICATE-----\n"
    "MIIEjTCCA3WgAwIBAgIQDQd4KhM/xvmlcpbhMf/ReTANBgkqhkiG9w0BAQsFADBh\n"
    "MQswCQYDVQQGEwJVUzEVMBMGA1UEChMMRGlnaUNlcnQgSW5jMRkwFwYDVQQLExB3\n"
    "d3cuZGlnaWNlcnQuY29tMSAwHgYDVQQDExdEaWdpQ2VydCBHbG9iYWwgUm9vdCBH\n"
    "MjAeFw0xNzExMDIxMjIzMzdaFw0yNzExMDIxMjIzMzdaMGAxCzAJBgNVBAYTAlVT\n"
    "MRUwEwYDVQQKEwxEaWdpQ2VydCBJbmMxGTAXBgNVBAsTEHd3dy5kaWdpY2VydC5j\n"
    "b20xHzAdBgNVBAMTFkdlb1RydXN0IFRMUyBSU0EgQ0EgRzEwggEiMA0GCSqGSIb3\n"
    "DQEBAQUAA4IBDwAwggEKAoIBAQC+F+jsvikKy/65LWEx/TMkCDIuWegh1Ngwvm4Q\n"
    "yISgP7oU5d79eoySG3vOhC3w/3jEMuipoH1fBtp7m0tTpsYbAhch4XA7rfuD6whU\n"
    "gajeErLVxoiWMPkC/DnUvbgi74BJmdBiuGHQSd7LwsuXpTEGG9fYXcbTVN5SATYq\n"
    "DfbexbYxTMwVJWoVb6lrBEgM3gBBqiiAiy800xu1Nq07JdCIQkBsNpFtZbIZhsDS\n"
    "fzlGWP4wEmBQ3O67c+ZXkFr2DcrXBEtHam80Gp2SNhou2U5U7UesDL/xgLK6/0d7\n"
    "6TnEVMSUVJkZ8VeZr+IUIlvoLrtjLbqugb0T3OYXW+CQU0kBAgMBAAGjggFAMIIB\n"
    "PDAdBgNVHQ4EFgQUlE/UXYvkpOKmgP792PkA76O+AlcwHwYDVR0jBBgwFoAUTiJU\n"
    "IBiV5uNu5g/6+rkS7QYXjzkwDgYDVR0PAQH/BAQDAgGGMB0GA1UdJQQWMBQGCCsG\n"
    "AQUFBwMBBggrBgEFBQcDAjASBgNVHRMBAf8ECDAGAQH/AgEAMDQGCCsGAQUFBwEB\n"
    "BCgwJjAkBggrBgEFBQcwAYYYaHR0cDovL29jc3AuZGlnaWNlcnQuY29tMEIGA1Ud\n"
    "HwQ7MDkwN6A1oDOGMWh0dHA6Ly9jcmwzLmRpZ2ljZXJ0LmNvbS9EaWdpQ2VydEds\n"
    "b2JhbFJvb3RHMi5jcmwwPQYDVR0gBDYwNDAyBgRVHSAAMCowKAYIKwYBBQUHAgEW\n"
    "HGh0dHBzOi8vd3d3LmRpZ2ljZXJ0LmNvbS9DUFMwDQYJKoZIhvcNAQELBQADggEB\n"
    "AIIcBDqC6cWpyGUSXAjjAcYwsK4iiGF7KweG97i1RJz1kwZhRoo6orU1JtBYnjzB\n"
    "c4+/sXmnHJk3mlPyL1xuIAt9sMeC7+vreRIF5wFBC0MCN5sbHwhNN1JzKbifNeP5\n"
    "ozpZdQFmkCo+neBiKR6HqIA+LMTMCMMuv2khGGuPHmtDze4GmEGZtYLyF8EQpa5Y\n"
    "jPuV6k2Cr/N3XxFpT3hRpt/3usU/Zb9wfKPtWpoznZ4/44c1p9rzFcZYrWkj3A+7\n"
    "TNBJE0GmP2fhXhP1D/XVfIW/h0yCJGEiV9Glm/uGOa3DXHlmbAcxSyCRraG+ZBkA\n"
    "7h4SeM6Y8l/7MBRpPCz6l8Y=\n"
    "-----END CERTIFICATE-----\n";

WiFiClient secureClient;
PubSubClient mqttClient(secureClient);
SemaphoreHandle_t HttpsRequestLock::mutex = nullptr;
Adafruit_MPU6050 mpu;
BLEServer* bleServer = nullptr;
BLECharacteristic* bleDataCharacteristic = nullptr;
BLECharacteristic* bleCommandCharacteristic = nullptr;
BLECharacteristic* bleLogCharacteristic = nullptr;
struct BleLogChunk {
  uint8_t length = 0;
  uint8_t data[BLE_LOG_CHUNK_SIZE] = {};
};
QueueHandle_t bleLogQueue = nullptr;


bool wifiWasConnected = false;
bool wifiConnectionLost = false;
std::atomic<bool> wifiStartupStarted(false);
bool wifiStartupPending = false;
bool gpsStartupHomePending = false;
unsigned long wifiStartupRequestedAt = 0;
bool timeWasSynchronized = false;
bool timeSyncStarted = false;
bool timeSyncFailed = false;
std::atomic<bool> weatherTimeReady(false);
bool oledReady = false;
std::atomic<bool> mpuReady(false);
bool sensorTaskStarted = false;
bool bleStarted = false;
bool bleAdvertisingStarted = false;
bool gpsLocationValid = false;
bool bleWasStartedBeforeWeather = false;
esp_reset_reason_t lastResetReason = ESP_RST_UNKNOWN;
std::atomic<bool> alarmTriggered(false);
bool aioSetupNoticeShown = false;
bool gpsUiActive = false;
bool gpsFixBeepStarted = false;
std::atomic<bool> bleClientConnected(false);
std::atomic<bool> pendingBleConnectBeep(false);
std::atomic<bool> pendingSosCommand(false);
std::atomic<bool> pendingClearCommand(false);
std::atomic<bool> pendingSensorFallNotice(false);
std::atomic<bool> pendingWeatherRefresh(false);
std::atomic<bool> weatherFetchFailed(false);
std::atomic<bool> weatherRequestInProgress(false);
std::atomic<bool> weatherBlePauseRequested(false);
std::atomic<bool> weatherBlePaused(false);
std::atomic<uint8_t> motionCaptureLabel(0);
std::atomic<uint32_t> motionCaptureGeneration(0);
std::atomic<uint32_t> motionCaptureDeadline(0);
std::atomic<bool> motionCaptureTimed(false);
std::atomic<uint8_t> pendingMotionCaptureStartedLabel(0);
std::atomic<uint8_t> pendingMotionCaptureCompletedLabel(0);
std::atomic<bool> pendingMotionCaptureStopped(false);
std::atomic<bool> pendingMotionCaptureBusy(false);
std::atomic<int> weatherLastErrorCode(0);
std::atomic<TftDisplay::WeatherFailureStage> weatherFailureStage(
    TftDisplay::WeatherFailureStage::None);
unsigned long lastWifiStatusReport = 0;
unsigned long lastBleAdvertisingAttempt = 0;
unsigned long lastMqttAttempt = 0;
unsigned long lastAioPublish = 0;
unsigned long lastBleUpdate = 0;
std::atomic<unsigned long> alarmStartedAt(0);
unsigned long timeSyncStartedAt = 0;
unsigned long lastTimeSyncFailure = 0;
unsigned long gpsSearchStartedAt = 0;
unsigned long buttonDebounceStartedAt = 0;
bool lastRawButtonState = HIGH;
bool stableButtonState = HIGH;
struct MpuReading {
  float accelerationXG = 0;
  float accelerationYG = 0;
  float accelerationZG = 0;
  float rotationXDegreesPerSecond = 0;
  float rotationYDegreesPerSecond = 0;
  float rotationZDegreesPerSecond = 0;
  float temperatureCelsius = 0;
};
struct MotionWindowSample {
  float accelerationMagnitudeG = 0;
  float gyroEnergy = 0;
  float pitchDegrees = 0;
};
struct MotionFeatures {
  float stdAccG = 0;
  float gyroEnergy = 0;
  float deltaPitchDegrees = 0;
  float peakToPeakG = 0;
};
enum class MotionDataLabel : uint8_t {
  None,
  LowMotion,
  Walking,
  Unsteady,
  Running,
  FallSimulation
};
const char* motionDataLabelName(MotionDataLabel label);
MotionDataLabel parseMotionDataLabel(const char* label);
MpuReading latestMpuReading;
portMUX_TYPE mpuReadingMux = portMUX_INITIALIZER_UNLOCKED;
struct GpsReading {
  double latitude = 0;
  double longitude = 0;
  bool valid = false;
};
portMUX_TYPE gpsReadingMux = portMUX_INITIALIZER_UNLOCKED;
double currentLatitude = 0;
double currentLongitude = 0;
uint8_t mapMagnification = 1;
TinyGPSPlus gps;

void logMessage(const String& msg);

enum class BuzzerSignal : uint8_t {
  None,
  Boot,
  GpsAcquired,
  WifiConnected,
  DataCaptureComplete
};

OledScene oledScene = OledScene::Startup;
OledScene oledReturnScene = OledScene::Startup;
BuzzerSignal buzzerSignal = BuzzerSignal::None;
unsigned long oledSceneStartedAt = 0;
unsigned long oledSceneHoldUntil = 0;
unsigned long buzzerSignalStepStartedAt = 0;
uint8_t buzzerSignalStep = 0;
char oledCommand[8] = "";

bool currentGpsFix();
void updateBleData();
MpuReading getMpuReading() {
  MpuReading reading;
  portENTER_CRITICAL(&mpuReadingMux);
  reading = latestMpuReading;
  portEXIT_CRITICAL(&mpuReadingMux);
  return reading;
}

void setMpuReading(const MpuReading& reading) {
  portENTER_CRITICAL(&mpuReadingMux);
  latestMpuReading = reading;
  portEXIT_CRITICAL(&mpuReadingMux);
}

GpsReading getGpsReading() {
  GpsReading reading;
  portENTER_CRITICAL(&gpsReadingMux);
  reading.latitude = currentLatitude;
  reading.longitude = currentLongitude;
  reading.valid = gpsLocationValid;
  portEXIT_CRITICAL(&gpsReadingMux);
  return reading;
}

TftDisplay::WeatherData latestWeatherData;
portMUX_TYPE weatherReadingMux = portMUX_INITIALIZER_UNLOCKED;

TftDisplay::WeatherData getWeatherReading() {
  TftDisplay::WeatherData reading;
  portENTER_CRITICAL(&weatherReadingMux);
  reading = latestWeatherData;
  portEXIT_CRITICAL(&weatherReadingMux);
  return reading;
}

void setWeatherReading(const TftDisplay::WeatherData& reading) {
  portENTER_CRITICAL(&weatherReadingMux);
  latestWeatherData = reading;
  ++latestWeatherData.revision;
  portEXIT_CRITICAL(&weatherReadingMux);
}

void setGpsReading(const GpsReading& reading) {
  portENTER_CRITICAL(&gpsReadingMux);
  currentLatitude = reading.latitude;
  currentLongitude = reading.longitude;
  gpsLocationValid = reading.valid;
  portEXIT_CRITICAL(&gpsReadingMux);
}

const char* findJsonFieldValue(const char* start, const char* end,
                               const char* name) {
  char key[48];
  const int keyLength = snprintf(key, sizeof(key), "\"%s\"", name);
  if (keyLength <= 0 || static_cast<size_t>(keyLength) >= sizeof(key)) {
    return nullptr;
  }

  const char* field = strstr(start, key);
  while (field != nullptr && (end == nullptr || field < end)) {
    const char* value = field + keyLength;
    while (*value == ' ' || *value == '\t' || *value == '\r' ||
           *value == '\n') {
      ++value;
    }
    if (*value == ':') {
      ++value;
      while (*value == ' ' || *value == '\t' || *value == '\r' ||
             *value == '\n') {
        ++value;
      }
      return value;
    }
    field = strstr(value, key);
  }
  return nullptr;
}

bool findJsonObject(const char* json, const char* name, const char*& start,
                    const char*& end) {
  start = findJsonFieldValue(json, nullptr, name);
  if (start == nullptr || *start != '{') return false;
  end = strchr(start, '}');
  return end != nullptr;
}

bool parseJsonNumber(const char* object, const char* objectEnd,
                     const char* name, float& value) {
  const char* number = findJsonFieldValue(object, objectEnd, name);
  if (number == nullptr) return false;
  char* numberEnd = nullptr;
  const float parsed = strtof(number, &numberEnd);
  if (numberEnd == number || !isfinite(parsed)) return false;
  value = parsed;
  return true;
}

bool parseJsonNumberArray(const char* object, const char* objectEnd,
                          const char* name, float* values, size_t count) {
  const char* value = findJsonFieldValue(object, objectEnd, name);
  if (value == nullptr || *value != '[') return false;
  ++value;

  for (size_t index = 0; index < count; ++index) {
    while (*value == ' ' || *value == '\t' || *value == '\r' ||
           *value == '\n') {
      ++value;
    }
    char* valueEnd = nullptr;
    const float parsed = strtof(value, &valueEnd);
    if (valueEnd == value || !isfinite(parsed)) return false;
    values[index] = parsed;
    value = valueEnd;
    while (*value == ' ' || *value == '\t' || *value == '\r' ||
           *value == '\n') {
      ++value;
    }
    if (index + 1 < count) {
      if (*value != ',') return false;
      ++value;
    }
  }
  return true;
}

bool parseJsonDateArray(const char* object, const char* objectEnd,
                        const char* name, char dates[][11], size_t count) {
  const char* value = findJsonFieldValue(object, objectEnd, name);
  if (value == nullptr || *value != '[') return false;
  ++value;

  for (size_t index = 0; index < count; ++index) {
    while (*value == ' ' || *value == '\t' || *value == '\r' ||
           *value == '\n') {
      ++value;
    }
    if (value >= objectEnd || *value != '"') return false;
    ++value;
    if (objectEnd - value <= 10 || value[4] != '-' || value[7] != '-') {
      return false;
    }
    for (size_t character = 0; character < 10; ++character) {
      if (character != 4 && character != 7 &&
          (value[character] < '0' || value[character] > '9')) {
        return false;
      }
      dates[index][character] = value[character];
    }
    if (value[10] != '"') return false;
    dates[index][10] = '\0';
    value += 11;
    while (*value == ' ' || *value == '\t' || *value == '\r' ||
           *value == '\n') {
      ++value;
    }
    if (index + 1 < count) {
      if (value >= objectEnd || *value != ',') return false;
      ++value;
    }
  }
  return true;
}

int weekdayIndexFromIsoDate(const char* date) {
  if (date[4] != '-' || date[7] != '-') return -1;
  const int year = (date[0] - '0') * 1000 + (date[1] - '0') * 100 +
                   (date[2] - '0') * 10 + (date[3] - '0');
  const int month = (date[5] - '0') * 10 + (date[6] - '0');
  const int day = (date[8] - '0') * 10 + (date[9] - '0');
  if (month < 1 || month > 12 || day < 1 || day > 31) return -1;

  static const int monthOffsets[] = {0, 3, 2, 5, 0, 3,
                                     5, 1, 4, 6, 2, 4};
  int adjustedYear = year;
  if (month < 3) --adjustedYear;
  return (adjustedYear + adjustedYear / 4 - adjustedYear / 100 +
          adjustedYear / 400 + monthOffsets[month - 1] + day) %
         7;
}

bool parseFirstClockValue(const char* object, const char* objectEnd,
                          const char* name, char clock[6]) {
  const char* value = findJsonFieldValue(object, objectEnd, name);
  if (value == nullptr || *value != '[' || value[1] != '"') return false;
  const char* timeSeparator = strchr(value + 2, 'T');
  if (timeSeparator == nullptr || timeSeparator + 5 >= objectEnd) return false;
  memcpy(clock, timeSeparator + 1, 5);
  clock[5] = '\0';
  return true;
}

bool parseWeatherResponse(const char* response,
                          TftDisplay::WeatherData& reading) {
  if (response == nullptr) return false;
  const char* current;
  const char* currentEnd;
  const char* hourly;
  const char* hourlyEnd;
  const char* daily;
  const char* dailyEnd;
  if (!findJsonObject(response, "current", current, currentEnd) ||
      !findJsonObject(response, "hourly", hourly, hourlyEnd) ||
      !findJsonObject(response, "daily", daily, dailyEnd)) {
    return false;
  }

  float currentWeatherCode = 0.0f;
  if (!parseJsonNumber(current, currentEnd, "temperature_2m",
                       reading.temperatureC) ||
      !parseJsonNumber(current, currentEnd, "apparent_temperature",
                       reading.apparentTemperatureC) ||
      !parseJsonNumber(current, currentEnd, "relative_humidity_2m",
                       reading.humidityPercent) ||
      !parseJsonNumber(current, currentEnd, "precipitation",
                       reading.precipitationMm) ||
      !parseJsonNumber(current, currentEnd, "pressure_msl",
                       reading.pressureHpa) ||
      !parseJsonNumber(current, currentEnd, "wind_speed_10m",
                       reading.windSpeedKmh) ||
      !parseJsonNumber(current, currentEnd, "wind_direction_10m",
                       reading.windDirectionDegrees) ||
      !parseJsonNumber(current, currentEnd, "wind_gusts_10m",
                       reading.windGustKmh) ||
      !parseJsonNumber(current, currentEnd, "uv_index", reading.uvIndex) ||
      !parseJsonNumber(current, currentEnd, "weather_code",
                       currentWeatherCode)) {
    return false;
  }

  float hourlyTemperatures[TftDisplay::WEATHER_HOURLY_COUNT];
  float hourlyPrecipitation[TftDisplay::WEATHER_HOURLY_COUNT];
  float hourlyCodes[TftDisplay::WEATHER_HOURLY_COUNT];
  float dailyMaximums[TftDisplay::WEATHER_DAILY_COUNT];
  float dailyMinimums[TftDisplay::WEATHER_DAILY_COUNT];
  float dailyPrecipitation[TftDisplay::WEATHER_DAILY_COUNT];
  float dailyCodes[TftDisplay::WEATHER_DAILY_COUNT];
  char dailyDates[TftDisplay::WEATHER_DAILY_COUNT][11];
  if (!parseJsonNumberArray(hourly, hourlyEnd, "temperature_2m",
                            hourlyTemperatures,
                            TftDisplay::WEATHER_HOURLY_COUNT) ||
      !parseJsonNumberArray(hourly, hourlyEnd, "precipitation_probability",
                            hourlyPrecipitation,
                            TftDisplay::WEATHER_HOURLY_COUNT) ||
      !parseJsonNumberArray(hourly, hourlyEnd, "weather_code", hourlyCodes,
                            TftDisplay::WEATHER_HOURLY_COUNT) ||
      !parseJsonNumberArray(daily, dailyEnd, "temperature_2m_max",
                            dailyMaximums, TftDisplay::WEATHER_DAILY_COUNT) ||
      !parseJsonNumberArray(daily, dailyEnd, "temperature_2m_min",
                            dailyMinimums, TftDisplay::WEATHER_DAILY_COUNT) ||
      !parseJsonNumberArray(daily, dailyEnd,
                            "precipitation_probability_max",
                            dailyPrecipitation,
                            TftDisplay::WEATHER_DAILY_COUNT) ||
      !parseJsonNumberArray(daily, dailyEnd, "weather_code", dailyCodes,
                            TftDisplay::WEATHER_DAILY_COUNT) ||
      !parseJsonDateArray(daily, dailyEnd, "time", dailyDates,
                          TftDisplay::WEATHER_DAILY_COUNT) ||
      !parseFirstClockValue(daily, dailyEnd, "sunrise", reading.sunrise) ||
      !parseFirstClockValue(daily, dailyEnd, "sunset", reading.sunset)) {
    return false;
  }

  if (reading.temperatureC < -100.0f || reading.temperatureC > 70.0f ||
      reading.apparentTemperatureC < -100.0f ||
      reading.apparentTemperatureC > 70.0f ||
      reading.humidityPercent < 0.0f || reading.humidityPercent > 100.0f ||
      reading.pressureHpa < 0.0f || reading.windDirectionDegrees < 0.0f ||
      reading.windDirectionDegrees > 360.0f || currentWeatherCode < 0.0f ||
      currentWeatherCode > 99.0f) {
    return false;
  }

  reading.weatherCode = static_cast<int>(currentWeatherCode);
  for (size_t index = 0; index < TftDisplay::WEATHER_HOURLY_COUNT; ++index) {
    reading.hourly[index].temperatureC = hourlyTemperatures[index];
    reading.hourly[index].precipitationProbability = hourlyPrecipitation[index];
    reading.hourly[index].weatherCode = static_cast<int>(hourlyCodes[index]);
  }

  for (size_t index = 0; index < TftDisplay::WEATHER_DAILY_COUNT; ++index) {
    reading.daily[index].maximumTemperatureC = dailyMaximums[index];
    reading.daily[index].minimumTemperatureC = dailyMinimums[index];
    reading.daily[index].precipitationProbability = dailyPrecipitation[index];
    reading.daily[index].weatherCode = static_cast<int>(dailyCodes[index]);
    const int weekday = weekdayIndexFromIsoDate(dailyDates[index]);
    if (weekday < 0 || weekday >= 7) return false;
    reading.daily[index].weekday = static_cast<uint8_t>(weekday);
  }

  reading.available = true;
  return true;
}

bool weatherDeadlineActive(unsigned long deadline) {
  return static_cast<int32_t>(millis() - deadline) < 0;
}

const char* weatherFailureStageName(
    TftDisplay::WeatherFailureStage stage) {
  switch (stage) {
    case TftDisplay::WeatherFailureStage::Url: return "URL";
    case TftDisplay::WeatherFailureStage::Lock: return "LOCK";
    case TftDisplay::WeatherFailureStage::Memory: return "MEM";
    case TftDisplay::WeatherFailureStage::Tls: return "TLS";
    case TftDisplay::WeatherFailureStage::Write: return "WRITE";
    case TftDisplay::WeatherFailureStage::Buffer: return "BUFFER";
    case TftDisplay::WeatherFailureStage::Read: return "READ";
    case TftDisplay::WeatherFailureStage::Json: return "JSON";
    case TftDisplay::WeatherFailureStage::Mqtt: return "MQTT";
    default: return "UNKNOWN";
  }
}

bool readWeatherLine(WiFiClientSecure& client, char* line, size_t capacity,
                    unsigned long deadline) {
  if (line == nullptr || capacity < 2) return false;
  size_t length = 0;
  while (weatherDeadlineActive(deadline)) {
    const int value = client.read();
    if (value < 0) {
      if (!client.connected()) return false;
      delay(1);
      continue;
    }
    if (value == '\n') {
      if (length > 0 && line[length - 1] == '\r') --length;
      line[length] = '\0';
      return true;
    }
    if (length + 1 >= capacity) return false;
    line[length++] = static_cast<char>(value);
  }
  return false;
}

bool readWeatherBytes(WiFiClientSecure& client, uint8_t* buffer, size_t length,
                      unsigned long deadline) {
  size_t received = 0;
  while (received < length && weatherDeadlineActive(deadline)) {
    const int count = client.read(buffer + received, length - received);
    if (count < 0) return false;
    if (count == 0) {
      if (!client.connected()) return false;
      delay(1);
      continue;
    }
    received += static_cast<size_t>(count);
  }
  return received == length;
}

bool weatherHeaderStartsWith(const char* line, const char* prefix) {
  while (*prefix != '\0') {
    if (*line == '\0' ||
        tolower(static_cast<unsigned char>(*line)) !=
            tolower(static_cast<unsigned char>(*prefix))) {
      return false;
    }
    ++line;
    ++prefix;
  }
  return true;
}

bool weatherHeaderContains(const char* value, const char* token) {
  const size_t tokenLength = strlen(token);
  for (; *value != '\0'; ++value) {
    size_t index = 0;
    while (index < tokenLength &&
           value[index] != '\0' &&
           tolower(static_cast<unsigned char>(value[index])) ==
               tolower(static_cast<unsigned char>(token[index]))) {
      ++index;
    }
    if (index == tokenLength) return true;
  }
  return false;
}

bool readWeatherResponse(WiFiClientSecure& client, int& responseCode,
                         char* response, size_t capacity, size_t& bodyLength) {
  char line[256];
  const unsigned long deadline = millis() + WEATHER_HTTP_TIMEOUT_MS;
  if (!readWeatherLine(client, line, sizeof(line), deadline) ||
      strncmp(line, "HTTP/", 5) != 0) {
    return false;
  }

  const char* codeStart = strchr(line, ' ');
  if (codeStart == nullptr) return false;
  char* codeEnd = nullptr;
  const long parsedCode = strtol(codeStart + 1, &codeEnd, 10);
  if (codeEnd == codeStart + 1 || parsedCode < 100 || parsedCode > 599) {
    return false;
  }
  responseCode = static_cast<int>(parsedCode);

  bool chunked = false;
  long contentLength = -1;
  for (;;) {
    if (!readWeatherLine(client, line, sizeof(line), deadline)) return false;
    if (line[0] == '\0') break;
    if (weatherHeaderStartsWith(line, "Transfer-Encoding:")) {
      chunked = weatherHeaderContains(strchr(line, ':') + 1, "chunked");
    } else if (weatherHeaderStartsWith(line, "Content-Length:")) {
      char* lengthEnd = nullptr;
      const long parsedLength = strtol(strchr(line, ':') + 1, &lengthEnd, 10);
      if (lengthEnd == strchr(line, ':') + 1 || parsedLength < 0) return false;
      contentLength = parsedLength;
    }
  }

  if (responseCode != 200) return false;
  bodyLength = 0;
  if (chunked) {
    for (;;) {
      if (!readWeatherLine(client, line, sizeof(line), deadline)) return false;
      char* chunkEnd = nullptr;
      const unsigned long chunkLength = strtoul(line, &chunkEnd, 16);
      if (chunkEnd == line || (chunkEnd != nullptr && *chunkEnd != '\0' &&
                               *chunkEnd != ';')) {
        return false;
      }
      if (chunkLength == 0) break;
      if (chunkLength > capacity - bodyLength - 1) return false;
      if (!readWeatherBytes(
              client, reinterpret_cast<uint8_t*>(response + bodyLength),
              chunkLength, deadline)) {
        return false;
      }
      bodyLength += chunkLength;
      response[bodyLength] = '\0';
      uint8_t trailing[2];
      if (!readWeatherBytes(client, trailing, sizeof(trailing), deadline) ||
          trailing[0] != '\r' || trailing[1] != '\n') {
        return false;
      }
    }
  } else if (contentLength >= 0) {
    if (static_cast<unsigned long>(contentLength) > capacity - 1) return false;
    bodyLength = static_cast<size_t>(contentLength);
    if (!readWeatherBytes(client, reinterpret_cast<uint8_t*>(response),
                          bodyLength, deadline)) {
      return false;
    }
    response[bodyLength] = '\0';
  } else {
    while (weatherDeadlineActive(deadline)) {
      const int available = client.available();
      if (available > 0) {
        if (bodyLength >= capacity - 1) return false;
        const size_t amount =
            static_cast<size_t>(available) < capacity - bodyLength - 1
                ? static_cast<size_t>(available)
                : capacity - bodyLength - 1;
        const int count = client.read(
            reinterpret_cast<uint8_t*>(response + bodyLength), amount);
        if (count < 0) return false;
        if (count > 0) {
          bodyLength += static_cast<size_t>(count);
          response[bodyLength] = '\0';
        }
      } else if (!client.connected()) {
        break;
      } else {
        delay(1);
      }
    }
  }
  return bodyLength > 0;
}

bool fetchWeather(double latitude, double longitude,
                  TftDisplay::WeatherData& reading, int& responseCode) {
  char request[896];
  const int requestLength = snprintf(
      request, sizeof(request),
      "GET /v1/forecast?latitude=%.6f&longitude=%.6f"
      "&current=temperature_2m,apparent_temperature,relative_humidity_2m,"
      "precipitation,weather_code,pressure_msl,wind_speed_10m,"
      "wind_direction_10m,wind_gusts_10m,uv_index"
      "&hourly=temperature_2m,precipitation_probability,weather_code"
      "&forecast_hours=6"
      "&daily=weather_code,temperature_2m_max,temperature_2m_min,"
      "precipitation_probability_max,sunrise,sunset"
      "&forecast_days=7&timezone=auto HTTP/1.1\r\n"
      "Host: api.open-meteo.com\r\n"
      "User-Agent: SmartFall/1.0\r\n"
      "Accept: application/json\r\n"
      "Accept-Encoding: identity\r\n"
      "Connection: close\r\n\r\n",
      latitude, longitude);
  if (requestLength <= 0 ||
      static_cast<size_t>(requestLength) >= sizeof(request)) {
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Url);
    responseCode = -1;
    return false;
  }

  HttpsRequestLock::Guard httpsLock(pdMS_TO_TICKS(5000));
  if (!httpsLock.locked()) {
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Lock);
    Serial.println(F("[Weather] HTTPS request lock timed out."));
    responseCode = -1;
    return false;
  }

  const size_t largestBlock =
      heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  if (largestBlock < WEATHER_TLS_MIN_BLOCK_BYTES) {
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Memory);
    Serial.printf(
        "[Weather] HTTPS skipped: largest free block %u B is below %u B.\n",
        static_cast<unsigned>(largestBlock),
        static_cast<unsigned>(WEATHER_TLS_MIN_BLOCK_BYTES));
    responseCode = -32001;
    return false;
  }

  WiFiClientSecure client;
  client.setCACertBundle(rootca_crt_bundle_start);
  client.setTimeout(WEATHER_HTTP_TIMEOUT_MS / 1000);
  client.setHandshakeTimeout(WEATHER_HTTP_TIMEOUT_MS / 1000);
  Serial.println(F("[Weather] Starting direct HTTPS request (8 s timeout)."));
  if (!client.connect("api.open-meteo.com", 443, WEATHER_HTTP_TIMEOUT_MS)) {
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Tls);
    char tlsError[128] = {};
    const int tlsCode = client.lastError(tlsError, sizeof(tlsError));
    Serial.printf(
        "[Weather] HTTPS connect failed (TLS %d: %s, WiFi=%d, RSSI=%d dBm, free=%u B, maxBlock=%u B).\n",
        tlsCode, tlsError[0] != '\0' ? tlsError : "no TLS detail",
        static_cast<int>(WiFi.status()), WiFi.RSSI(),
        static_cast<unsigned>(ESP.getFreeHeap()),
        static_cast<unsigned>(
            heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
    client.stop();
    responseCode = tlsCode;
    return false;
  }

  if (client.write(reinterpret_cast<const uint8_t*>(request),
                   static_cast<size_t>(requestLength)) !=
      static_cast<size_t>(requestLength)) {
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Write);
    Serial.println(F("[Weather] HTTPS request write failed."));
    client.stop();
    responseCode = -1;
    return false;
  }

  char* response = static_cast<char*>(
      heap_caps_malloc(WEATHER_MAX_RESPONSE_BYTES + 1, MALLOC_CAP_8BIT));
  if (response == nullptr) {
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Buffer);
    Serial.printf(
        "[Weather] Could not allocate %u B response buffer (free=%u B, maxBlock=%u B).\n",
        static_cast<unsigned>(WEATHER_MAX_RESPONSE_BYTES + 1),
        static_cast<unsigned>(ESP.getFreeHeap()),
        static_cast<unsigned>(
            heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
    client.stop();
    responseCode = -1;
    return false;
  }
  size_t responseLength = 0;
  const bool received = readWeatherResponse(
      client, responseCode, response, WEATHER_MAX_RESPONSE_BYTES + 1,
      responseLength);
  client.stop();
  if (!received) {
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Read);
    Serial.printf("[Weather] HTTPS response read failed (HTTP %d, bytes=%u).\n",
                  responseCode, static_cast<unsigned>(responseLength));
    heap_caps_free(response);
    if (responseCode == HTTP_CODE_OK) responseCode = -3;
    return false;
  }
  const bool parsed = parseWeatherResponse(response, reading);
  heap_caps_free(response);
  if (!parsed) {
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Json);
    Serial.printf("[Weather] Invalid API response (len=%u)\n",
                  static_cast<unsigned>(responseLength));
    responseCode = -4;
    return false;
  }
  return true;
}


std::atomic<bool> allowWeatherFetch(false);

void weatherFetchTask(void*) {
  bool hasLocation = false;
  bool lastFetchSucceeded = false;
  unsigned long lastAttempt = 0;
  double lastLatitude = 0.0;
  double lastLongitude = 0.0;

  for (;;) {
    if (WiFi.status() != WL_CONNECTED || !allowWeatherFetch.load() ||
        !weatherTimeReady.load()) {
      vTaskDelay(pdMS_TO_TICKS(500));
      continue;
    }


    GpsReading location = getGpsReading();
    location.valid = location.valid && currentGpsFix();
    if (!location.valid) {
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    const bool refreshRequested = pendingWeatherRefresh.load();
    const bool locationChanged =
        !hasLocation || fabs(location.latitude - lastLatitude) >= 0.02 ||
        fabs(location.longitude - lastLongitude) >= 0.02;
    const unsigned long retryInterval =
        lastFetchSucceeded ? WEATHER_REFRESH_INTERVAL_MS
                           : WEATHER_RETRY_INTERVAL_MS;
    const unsigned long elapsedSinceAttempt = millis() - lastAttempt;
    const bool refreshDue = elapsedSinceAttempt >= retryInterval;
    const bool locationRefreshDue =
        locationChanged &&
        elapsedSinceAttempt >= WEATHER_RETRY_INTERVAL_MS;
    const bool manualRefreshDue =
        refreshRequested &&
        (!hasLocation ||
         elapsedSinceAttempt >= WEATHER_RETRY_INTERVAL_MS);
    if (manualRefreshDue) pendingWeatherRefresh.store(false);
    if (hasLocation && !refreshDue && !locationRefreshDue &&
        !manualRefreshDue) {
      vTaskDelay(pdMS_TO_TICKS(1000));
      continue;
    }

    hasLocation = true;
    lastLatitude = location.latitude;
    lastLongitude = location.longitude;

    Serial.printf(
        "[Weather] Fetching lat=%.4f, lon=%.4f, free=%u B, maxBlock=%u B\n",
                  location.latitude, location.longitude,
                  static_cast<unsigned>(ESP.getFreeHeap()),
                  static_cast<unsigned>(
                      heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
    TftDisplay::WeatherData reading;
    int responseCode = -1;
    weatherFetchFailed.store(false);
    weatherLastErrorCode.store(0);
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::None);
    weatherRequestInProgress.store(true);
    weatherBlePauseRequested.store(true);
    const unsigned long blePauseStartedAt = millis();
    while (!weatherBlePaused.load() &&
           millis() - blePauseStartedAt < WEATHER_BLE_PAUSE_TIMEOUT_MS) {
      vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (weatherBlePaused.load()) {
      lastFetchSucceeded = fetchWeather(location.latitude, location.longitude,
                                        reading, responseCode);
    } else {
      weatherBlePauseRequested.store(false);
      weatherFailureStage.store(TftDisplay::WeatherFailureStage::Memory);
      responseCode = -32002;
    }
    weatherRequestInProgress.store(false);
    lastAttempt = millis();
    Serial.printf(
        "[Weather] After request: free=%u B, maxBlock=%u B, stackHighWater=%u\n",
        static_cast<unsigned>(ESP.getFreeHeap()),
        static_cast<unsigned>(
            heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)),
        static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
    if (lastFetchSucceeded) {
      setWeatherReading(reading);
      Serial.printf("[Weather] Updated: %.1f C, code %d\n",
                    reading.temperatureC, reading.weatherCode);
    } else {
      weatherFetchFailed.store(true);
      weatherLastErrorCode.store(responseCode);
      char summary[144];
      snprintf(summary, sizeof(summary),
               "[Weather] failed stage=%s code=%d wifi=%d rssi=%d free=%u maxBlock=%u",
               weatherFailureStageName(weatherFailureStage.load()),
               responseCode, static_cast<int>(WiFi.status()), WiFi.RSSI(),
               static_cast<unsigned>(ESP.getFreeHeap()),
               static_cast<unsigned>(
                   heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
      logMessage(String(summary));
    }
  }
}


bool weatherTaskStarted = false;
unsigned long weatherTaskNextStartAt = 0;
void startWeatherTask() {
  if (weatherTaskStarted) return;
  const unsigned long now = millis();
  if (weatherTaskNextStartAt != 0 &&
      static_cast<int32_t>(now - weatherTaskNextStartAt) < 0) {
    return;
  }
  const BaseType_t taskCreated = xTaskCreatePinnedToCore(
      weatherFetchTask, "Weather", 6144, nullptr, 1, nullptr, 0);
  if (taskCreated == pdPASS) {
    weatherTaskStarted = true;
    weatherTaskNextStartAt = 0;
    weatherFetchFailed.store(false);
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::None);
  } else {
    weatherTaskNextStartAt = now + WEATHER_TASK_RETRY_INTERVAL_MS;
    weatherFetchFailed.store(true);
    weatherLastErrorCode.store(-6);
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::Memory);
    Serial.printf(
        "[Weather] Background task creation failed: free=%u B, maxBlock=%u B; retry in %u ms.\n",
        static_cast<unsigned>(ESP.getFreeHeap()),
        static_cast<unsigned>(
            heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)),
        static_cast<unsigned>(WEATHER_TASK_RETRY_INTERVAL_MS));
  }
}

class FallBleServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    if (bleLogQueue != nullptr) xQueueReset(bleLogQueue);
    bleClientConnected.store(true);
    pendingBleConnectBeep.store(true);
  }

  void onDisconnect(BLEServer*) override {
    bleClientConnected.store(false);
    if (motionCaptureTimed.exchange(false)) {
      motionCaptureDeadline.store(0);
      motionCaptureLabel.store(static_cast<uint8_t>(MotionDataLabel::None));
      motionCaptureGeneration.fetch_add(1);
      pendingMotionCaptureStopped.store(true);
    }
    if (weatherBlePauseRequested.load()) return;
    if (bleLogQueue != nullptr) xQueueReset(bleLogQueue);
    BLEAdvertising* advertising = BLEDevice::getAdvertising();
    if (!advertising) {
      Serial.println(F("BLE 中斷後重新廣播失敗。"));
    } else {
      advertising->start();
      Serial.println(F("BLE 已中斷，重新廣播要求已送出。"));
    }
  }
};

void processBleLogQueue() {
  static unsigned long lastChunkSentAt = 0;
  if (bleLogQueue == nullptr || !bleClientConnected.load() ||
      !bleLogCharacteristic || millis() - lastChunkSentAt < 20) {
    return;
  }

  BleLogChunk chunk;
  if (xQueueReceive(bleLogQueue, &chunk, 0) == pdPASS) {
    bleLogCharacteristic->setValue(std::string(
        reinterpret_cast<const char*>(chunk.data), chunk.length));
    bleLogCharacteristic->notify();
    lastChunkSentAt = millis();
  }
}

class FallBleCommandCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* characteristic) override {
    const size_t len = characteristic->getLength();
    const uint8_t* data = characteristic->getData();
    if (len == 3 && memcmp(data, "SOS", 3) == 0) {
      pendingSosCommand.store(true);
    } else if (len == 5 && memcmp(data, "CLEAR", 5) == 0) {
      pendingClearCommand.store(true);
    } else if (len > 7 && memcmp(data, "SAMPLE,", 7) == 0) {
      char labelText[24] = {};
      const size_t labelLength = len - 7;
      if (labelLength >= sizeof(labelText)) {
        pendingMotionCaptureBusy.store(true);
        return;
      }
      memcpy(labelText, data + 7, labelLength);
      if (strcmp(labelText, "STOP") == 0) {
        motionCaptureTimed.store(false);
        motionCaptureDeadline.store(0);
        motionCaptureLabel.store(
            static_cast<uint8_t>(MotionDataLabel::None));
        motionCaptureGeneration.fetch_add(1);
        pendingMotionCaptureStopped.store(true);
        return;
      }
      const MotionDataLabel label = parseMotionDataLabel(labelText);
      if (label == MotionDataLabel::None ||
          motionCaptureLabel.load() !=
              static_cast<uint8_t>(MotionDataLabel::None)) {
        pendingMotionCaptureBusy.store(true);
        return;
      }
      motionCaptureDeadline.store(millis() + MOTION_BLE_CAPTURE_DURATION_MS);
      motionCaptureTimed.store(true);
      motionCaptureLabel.store(static_cast<uint8_t>(label));
      motionCaptureGeneration.fetch_add(1);
      pendingMotionCaptureStartedLabel.store(static_cast<uint8_t>(label));
    }
  }
};
void logMessage(const String& msg) {
  Serial.println(msg);
  if (bleLogQueue != nullptr && bleClientConnected.load()) {
    String line = msg + "\n";
    const char* bytes = line.c_str();
    const size_t length = line.length();
    for (size_t offset = 0; offset < length; offset += BLE_LOG_CHUNK_SIZE) {
      BleLogChunk chunk;
      const size_t remaining = length - offset;
      chunk.length = static_cast<uint8_t>(
          remaining < BLE_LOG_CHUNK_SIZE ? remaining : BLE_LOG_CHUNK_SIZE);
      memcpy(chunk.data, bytes + offset, chunk.length);
      if (xQueueSend(bleLogQueue, &chunk, 0) != pdPASS) {
        Serial.println(F("[BLE] 日誌佇列已滿，部分藍牙日誌未傳送。"));
        break;
      }
    }
  }
}

const char* resetReasonDescription(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_UNKNOWN: return "Unknown";
    case ESP_RST_POWERON: return "Power-on";
    case ESP_RST_EXT: return "External reset";
    case ESP_RST_SW: return "Software reset";
    case ESP_RST_PANIC: return "Panic / exception";
    case ESP_RST_INT_WDT: return "Interrupt watchdog";
    case ESP_RST_TASK_WDT: return "Task watchdog";
    case ESP_RST_WDT: return "Other watchdog";
    case ESP_RST_DEEPSLEEP: return "Deep-sleep wake";
    case ESP_RST_BROWNOUT: return "Brownout";
    case ESP_RST_SDIO: return "SDIO reset";
    default: return "Unrecognized reset reason";
  }
}

void reportMemorySnapshot(const char* stage) {
  Serial.printf(
      "[Memory] %s | free=%u B | min=%u B | largest 8-bit block=%u B\n",
      stage, static_cast<unsigned>(ESP.getFreeHeap()),
      static_cast<unsigned>(ESP.getMinFreeHeap()),
      static_cast<unsigned>(
          heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
}

const char* osmMapStatusName(OsmMap::Status status) {
  switch (status) {
    case OsmMap::Status::Unavailable: return "Unavailable";
    case OsmMap::Status::Idle: return "Idle";
    case OsmMap::Status::Loading: return "Loading";
    case OsmMap::Status::Ready: return "Ready";
    case OsmMap::Status::Error: return "Error";
    default: return "Unknown";
  }
}

void logOsmMapStatus() {
  String message = "OSM Map | status:" +
      String(osmMapStatusName(OsmMap::status())) +
      " error:" + String(OsmMap::lastError()) +
      " | free:" + String(ESP.getFreeHeap()) +
      " B max block:" +
      String(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)) + " B";
  logMessage(message);
}

void sendBleStatusSnapshot() {
  logMessage(F("=== 藍牙已連線，目前系統狀態 ==="));
  logMessage("本次開機重置原因：" +
             String(resetReasonDescription(lastResetReason)) + " (" +
             String(static_cast<int>(lastResetReason)) + ")");
  logMessage("開機記憶體 | free:" + String(ESP.getFreeHeap()) +
             " B | min:" + String(ESP.getMinFreeHeap()) +
             " B | max block:" +
             String(heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)) +
             " B");
  if (WiFi.status() == WL_CONNECTED) {
    logMessage("Wi-Fi：已連線 (" + WiFi.SSID() + ")");
    logMessage("IP 位址：" + WiFi.localIP().toString());
    logMessage("訊號強度：" + String(WiFi.RSSI()) + " dBm");
  } else {
    logMessage("Wi-Fi：未連線 (狀態碼：" + String(static_cast<int>(WiFi.status())) + ")");
  }
  const GpsReading location = getGpsReading();
  logMessage(String("GPS 定位：") +
             (currentGpsFix() ? "已定位" : "搜尋中"));
  if (currentGpsFix()) {
    logMessage("GPS 座標：" + String(location.latitude, 6) + ", " +
               String(location.longitude, 6));
  }
  logMessage(String("MPU6050：") +
             (mpuReady.load() ? "已啟動" : "未啟動"));
  logMessage(String("跌倒警報：") + (alarmTriggered.load() ? "觸發" : "未觸發"));
  logMessage(String("雲端連線：") + (mqttClient.connected() ? "Adafruit IO 已連線" : "未連線"));
  logOsmMapStatus();
}
extern TaskHandle_t sensorTaskHandle;
void startBleServer() {
  if (bleStarted) return;

  reportMemorySnapshot("before BLE service start");
  if (sensorTaskHandle != nullptr) vTaskSuspend(sensorTaskHandle);
  bleServer = BLEDevice::createServer();
  bleServer->setCallbacks(new FallBleServerCallbacks());
  BLEService* service = bleServer->createService(BLE_SERVICE_UUID);

  bleDataCharacteristic = service->createCharacteristic(
      BLE_DATA_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  bleDataCharacteristic->addDescriptor(new BLE2902());
  bleCommandCharacteristic = service->createCharacteristic(
      BLE_COMMAND_UUID,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  bleCommandCharacteristic->setCallbacks(new FallBleCommandCallbacks());
  bleLogCharacteristic = service->createCharacteristic(
      BLE_LOG_UUID,
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  bleLogCharacteristic->addDescriptor(new BLE2902());
  service->start();
  bleLogQueue = xQueueCreate(BLE_LOG_QUEUE_DEPTH, sizeof(BleLogChunk));
  if (bleLogQueue == nullptr) {
    Serial.println(F("[BLE] 日誌佇列建立失敗，藍牙日誌串流停用。"));
  } else {
    Serial.println(F("[BLE] 日誌佇列已啟用，由主迴圈限速傳送。"));
  }
  pinMode(CLEAR_BUTTON_PIN, INPUT_PULLUP);
  bleStarted = true;
  if (sensorTaskHandle != nullptr) vTaskResume(sensorTaskHandle);
  updateBleData();
  Serial.println(F("BLE 服務已初始化。"));
  reportMemorySnapshot("after BLE initialization");
}

void startBleAdvertising() {
  if (!bleStarted || bleAdvertisingStarted ||
      (lastBleAdvertisingAttempt != 0 &&
       millis() - lastBleAdvertisingAttempt < 5000)) {
    return;
  }
  lastBleAdvertisingAttempt = millis();
  BLEAdvertising* advertising = BLEDevice::getAdvertising();
  if (!advertising) {
    Serial.println(F("BLE 廣播服務不可用。"));
    return;
  }
  advertising->addServiceUUID(BLE_SERVICE_UUID);
  advertising->setScanResponse(true);
  advertising->start();
  bleAdvertisingStarted = true;
  Serial.println(F("BLE 廣播啟動要求已送出。"));
}

void serviceWeatherBlePause() {
  if (weatherBlePauseRequested.load() && !weatherBlePaused.load()) {
    bleWasStartedBeforeWeather = bleStarted;
    if (bleStarted) {
      Serial.println(F("[BLE] 暫停 BLE，釋放記憶體以進行天氣 HTTPS 請求。"));
      bleClientConnected.store(false);
      bleAdvertisingStarted = false;
      bleStarted = false;
      if (bleLogQueue != nullptr) {
        vQueueDelete(bleLogQueue);
        bleLogQueue = nullptr;
      }
      BLEDevice::deinit(false);
      bleServer = nullptr;
      bleDataCharacteristic = nullptr;
      bleCommandCharacteristic = nullptr;
      bleLogCharacteristic = nullptr;
      reportMemorySnapshot("BLE paused for weather HTTPS");
    }
    weatherBlePaused.store(true);
    return;
  }

  if (!weatherBlePaused.load() || weatherRequestInProgress.load()) return;

  if (bleWasStartedBeforeWeather) {
    BLEDevice::init(BLE_DEVICE_NAME);
    esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_N0);
    BLEDevice::setMTU(64);
    lastBleAdvertisingAttempt = 0;
    startBleServer();
    weatherBlePauseRequested.store(false);
    startBleAdvertising();
    Serial.println(F("[BLE] 天氣請求完成，BLE 已恢復廣播。"));
  }

  bleWasStartedBeforeWeather = false;
  weatherBlePauseRequested.store(false);
  weatherBlePaused.store(false);
}

void updateBleData() {
  if (!bleDataCharacteristic) return;

  const MpuReading reading = getMpuReading();
  const GpsReading location = getGpsReading();
  const int32_t latitude = static_cast<int32_t>(lround(location.latitude * 1000000.0));
  const int32_t longitude = static_cast<int32_t>(lround(location.longitude * 1000000.0));
  const bool wifiStarted = wifiStartupStarted.load();
  const wl_status_t wifiStatus = WiFi.status();
  const bool wifiConnected = wifiStarted && wifiStatus == WL_CONNECTED;
  uint8_t payload[39] = {};
  for (uint8_t index = 0; index < 4; ++index) {
    payload[index] = static_cast<uint8_t>(
        static_cast<uint32_t>(latitude) >> (index * 8));
    payload[index + 4] = static_cast<uint8_t>(
        static_cast<uint32_t>(longitude) >> (index * 8));
  }
  payload[8] = (location.valid ? 0x01 : 0x00) |
               (alarmTriggered.load() ? 0x02 : 0x00) |
               (mpuReady.load() ? 0x04 : 0x00) |
               (wifiConnected ? 0x08 : 0x00);
  memcpy(payload + 9, &reading.accelerationXG, sizeof(float));
  memcpy(payload + 13, &reading.accelerationYG, sizeof(float));
  memcpy(payload + 17, &reading.accelerationZG, sizeof(float));
  memcpy(payload + 21, &reading.rotationXDegreesPerSecond, sizeof(float));
  memcpy(payload + 25, &reading.rotationYDegreesPerSecond, sizeof(float));
  memcpy(payload + 29, &reading.rotationZDegreesPerSecond, sizeof(float));
  memcpy(payload + 33, &reading.temperatureCelsius, sizeof(float));
  payload[37] = wifiStarted ? static_cast<uint8_t>(wifiStatus) : 0xFF;
  payload[38] = wifiConnected ? static_cast<uint8_t>(
      static_cast<int8_t>(WiFi.RSSI())) : 0;
  bleDataCharacteristic->setValue(payload, sizeof(payload));
  if (bleClientConnected.load()) {
    bleDataCharacteristic->notify();
  }
}

void triggerAlarm(const char* reason) {
  if (alarmTriggered.exchange(true)) return;
  alarmStartedAt.store(millis());
  logMessage(String("警報已觸發：") + reason);
}

void clearAlarm(const char* reason) {
  if (!alarmTriggered.exchange(false)) return;
  digitalWrite(LED_A_PIN, LOW);
  digitalWrite(LED_B_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  logMessage(String("警報已解除：") + reason);
}

bool readMpu6050Reading(MpuReading& reading) {
  constexpr uint8_t REGISTER_START = 0x3B;
  constexpr size_t REGISTER_COUNT = 14;
  Wire1.beginTransmission(MPU6050_I2CADDR_DEFAULT);
  if (Wire1.write(REGISTER_START) != 1) {
    Wire1.endTransmission();
    return false;
  }
  if (Wire1.endTransmission(false) != 0 ||
      Wire1.requestFrom(static_cast<uint8_t>(MPU6050_I2CADDR_DEFAULT),
                        REGISTER_COUNT, true) != REGISTER_COUNT) {
    while (Wire1.available()) Wire1.read();
    return false;
  }

  uint8_t registers[REGISTER_COUNT];
  for (size_t index = 0; index < REGISTER_COUNT; ++index) {
    const int value = Wire1.read();
    if (value < 0) return false;
    registers[index] = static_cast<uint8_t>(value);
  }

  const auto readSigned = [&registers](size_t index) {
    const uint16_t value =
        (static_cast<uint16_t>(registers[index]) << 8) | registers[index + 1];
    return static_cast<int16_t>(value);
  };
  reading.accelerationXG = readSigned(0) / 4096.0f;
  reading.accelerationYG = readSigned(2) / 4096.0f;
  reading.accelerationZG = readSigned(4) / 4096.0f;
  reading.temperatureCelsius = readSigned(6) / 340.0f + 36.53f;
  reading.rotationXDegreesPerSecond = readSigned(8) / 65.5f;
  reading.rotationYDegreesPerSecond = readSigned(10) / 65.5f;
  reading.rotationZDegreesPerSecond = readSigned(12) / 65.5f;
  return true;
}

void configureMpu() {
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
}

MotionFeatures extractMotionFeatures(
    const MotionWindowSample samples[MOTION_WINDOW_SAMPLES],
    uint8_t oldestIndex) {
  MotionFeatures features;
  float sumAcceleration = 0;
  float sumAccelerationSquared = 0;
  float sumGyroEnergy = 0;
  float minimumAcceleration = samples[oldestIndex].accelerationMagnitudeG;
  float maximumAcceleration = minimumAcceleration;

  for (uint8_t offset = 0; offset < MOTION_WINDOW_SAMPLES; ++offset) {
    const uint8_t index =
        (oldestIndex + offset) % MOTION_WINDOW_SAMPLES;
    const float acceleration = samples[index].accelerationMagnitudeG;
    sumAcceleration += acceleration;
    sumAccelerationSquared += acceleration * acceleration;
    sumGyroEnergy += samples[index].gyroEnergy;
    if (acceleration < minimumAcceleration) minimumAcceleration = acceleration;
    if (acceleration > maximumAcceleration) maximumAcceleration = acceleration;
  }

  const float meanAcceleration = sumAcceleration / MOTION_WINDOW_SAMPLES;
  const float variance = fmaxf(
      0.0f, sumAccelerationSquared / MOTION_WINDOW_SAMPLES -
                meanAcceleration * meanAcceleration);
  const uint8_t newestIndex =
      (oldestIndex + MOTION_WINDOW_SAMPLES - 1) % MOTION_WINDOW_SAMPLES;
  features.stdAccG = sqrtf(variance);
  features.gyroEnergy = sumGyroEnergy / MOTION_WINDOW_SAMPLES;
  features.deltaPitchDegrees =
      samples[newestIndex].pitchDegrees - samples[oldestIndex].pitchDegrees;
  if (features.deltaPitchDegrees > 180.0f) {
    features.deltaPitchDegrees -= 360.0f;
  } else if (features.deltaPitchDegrees < -180.0f) {
    features.deltaPitchDegrees += 360.0f;
  }
  features.peakToPeakG = maximumAcceleration - minimumAcceleration;
  return features;
}

const char* classifyMotion(const MotionFeatures& features) {
  const float gyroRms = sqrtf(fmaxf(features.gyroEnergy, 0.0f));
  if (fabsf(features.deltaPitchDegrees) >=
          MOTION_FALL_DELTA_PITCH_MIN_DEG &&
      features.peakToPeakG >= MOTION_FALL_PEAK_TO_PEAK_MIN_G &&
      gyroRms >= MOTION_UNSTEADY_GYRO_RMS_MIN_DPS) {
    return "FALL_CANDIDATE";
  }
  if (features.stdAccG >= MOTION_RUN_STD_MIN_G) return "RUNNING";
  if (features.stdAccG >= MOTION_UNSTEADY_STD_MIN_G ||
      gyroRms >= MOTION_UNSTEADY_GYRO_RMS_MIN_DPS) {
    return "UNSTEADY";
  }
  if (features.stdAccG >= MOTION_WALK_STD_MIN_G) return "WALKING";
  return "LOW_MOTION";
}

const char* motionDataLabelName(MotionDataLabel label) {
  switch (label) {
    case MotionDataLabel::LowMotion: return "LOW_MOTION";
    case MotionDataLabel::Walking: return "WALKING";
    case MotionDataLabel::Unsteady: return "UNSTEADY";
    case MotionDataLabel::Running: return "RUNNING";
    case MotionDataLabel::FallSimulation: return "FALL_SIM";
    default: return "NONE";
  }
}

MotionDataLabel parseMotionDataLabel(const char* label) {
  if (strcmp(label, "LOW_MOTION") == 0) return MotionDataLabel::LowMotion;
  if (strcmp(label, "WALKING") == 0) return MotionDataLabel::Walking;
  if (strcmp(label, "UNSTEADY") == 0) return MotionDataLabel::Unsteady;
  if (strcmp(label, "RUNNING") == 0) return MotionDataLabel::Running;
  if (strcmp(label, "FALL_SIM") == 0) return MotionDataLabel::FallSimulation;
  return MotionDataLabel::None;
}

void processMotionCaptureSerial() {
  static char command[32] = {};
  static size_t commandLength = 0;
  static bool commandOverflow = false;

  while (Serial.available() > 0) {
    const int value = Serial.read();
    if (value == '\r') continue;
    if (value != '\n') {
      if (commandLength + 1 < sizeof(command)) {
        command[commandLength++] = static_cast<char>(value);
      } else {
        commandOverflow = true;
      }
      continue;
    }

    command[commandLength] = '\0';
    if (commandOverflow) {
      Serial.println(F("[Dataset] Command too long; send HELP."));
    } else if (strcmp(command, "HELP") == 0) {
      Serial.println(F("[Dataset] Commands: LABEL=LOW_MOTION, LABEL=WALKING, "
                       "LABEL=UNSTEADY, LABEL=RUNNING, LABEL=FALL_SIM, STOP"));
    } else if (strcmp(command, "STOP") == 0) {
      motionCaptureTimed.store(false);
      motionCaptureDeadline.store(0);
      motionCaptureLabel.store(
          static_cast<uint8_t>(MotionDataLabel::None));
      motionCaptureGeneration.fetch_add(1);
      pendingMotionCaptureStopped.store(true);
      Serial.println(F("[Dataset] Capture stopped."));
    } else if (strncmp(command, "LABEL=", 6) == 0) {
      const MotionDataLabel label = parseMotionDataLabel(command + 6);
      if (label == MotionDataLabel::None) {
        Serial.println(F("[Dataset] Unknown label; send HELP."));
      } else {
        motionCaptureTimed.store(false);
        motionCaptureDeadline.store(0);
        motionCaptureLabel.store(static_cast<uint8_t>(label));
        motionCaptureGeneration.fetch_add(1);
        Serial.printf("[Dataset] Recording label=%s\n",
                      motionDataLabelName(label));
        Serial.println(F("#DATA,ms,label,rule_class,std_acc_g,"
                         "gyro_energy_dps2,delta_pitch_deg,peak_to_peak_g"));
      }
    } else if (commandLength > 0) {
      Serial.println(F("[Dataset] Unknown command; send HELP."));
    }

    commandLength = 0;
    commandOverflow = false;
  }
}

void readFallSensor() {
  static uint8_t consecutiveImpactSamples = 0;
  static uint8_t consecutiveReadFailures = 0;
  static unsigned long nextMpuRetryAt = 0;
  static MotionWindowSample motionWindow[MOTION_WINDOW_SAMPLES] = {};
  static uint8_t motionWindowIndex = 0;
  static uint8_t motionWindowCount = 0;
  static unsigned long lastMotionLogAt = 0;
  static uint32_t lastCaptureGeneration = 0;
  static MotionDataLabel activeMotionLabel = MotionDataLabel::None;

  const uint32_t captureGeneration = motionCaptureGeneration.load();
  if (captureGeneration != lastCaptureGeneration) {
    lastCaptureGeneration = captureGeneration;
    activeMotionLabel = static_cast<MotionDataLabel>(
        motionCaptureLabel.load());
    motionWindowIndex = 0;
    motionWindowCount = 0;
    lastMotionLogAt = millis();
  }
  const uint32_t captureDeadline = motionCaptureDeadline.load();
  if (activeMotionLabel != MotionDataLabel::None &&
      motionCaptureTimed.load() &&
      static_cast<int32_t>(millis() - captureDeadline) >= 0) {
    pendingMotionCaptureCompletedLabel.store(
        static_cast<uint8_t>(activeMotionLabel));
    motionCaptureTimed.store(false);
    motionCaptureLabel.store(static_cast<uint8_t>(MotionDataLabel::None));
    motionCaptureDeadline.store(0);
    motionCaptureGeneration.fetch_add(1);
    activeMotionLabel = MotionDataLabel::None;
    motionWindowIndex = 0;
    motionWindowCount = 0;
    lastMotionLogAt = millis();
  }

  if (!mpuReady.load()) {
    if (nextMpuRetryAt != 0 &&
        static_cast<int32_t>(millis() - nextMpuRetryAt) < 0) {
      return;
    }
    mpuReady.store(mpu.begin(MPU6050_I2CADDR_DEFAULT, &Wire1));
    if (!mpuReady.load()) {
      nextMpuRetryAt = millis() + MPU_RETRY_INTERVAL_MS;
      Serial.println(F("[MPU] I2C recovery probe failed; retrying."));
      return;
    }
    configureMpu();
    consecutiveReadFailures = 0;
    nextMpuRetryAt = 0;
    Serial.println(F("[MPU] Sensor recovered."));
  }

  MpuReading reading;
  if (!readMpu6050Reading(reading)) {
    consecutiveImpactSamples = 0;
    motionWindowIndex = 0;
    motionWindowCount = 0;
    if (consecutiveReadFailures < MPU_READ_FAILURE_LIMIT) {
      ++consecutiveReadFailures;
    }
    if (consecutiveReadFailures >= MPU_READ_FAILURE_LIMIT) {
      mpuReady.store(false);
      nextMpuRetryAt = millis() + MPU_RETRY_INTERVAL_MS;
      Serial.println(F("[MPU] Repeated I2C read failures; pausing sensor reads."));
    }
    return;
  }
  consecutiveReadFailures = 0;
  setMpuReading(reading);

  const float totalG = sqrtf(reading.accelerationXG * reading.accelerationXG +
                             reading.accelerationYG * reading.accelerationYG +
                             reading.accelerationZG * reading.accelerationZG);
  const float pitchDegrees =
      atan2f(reading.accelerationXG,
             sqrtf(reading.accelerationYG * reading.accelerationYG +
                   reading.accelerationZG * reading.accelerationZG)) *
      57.2957795f;
  const float gyroEnergy =
      reading.rotationXDegreesPerSecond *
          reading.rotationXDegreesPerSecond +
      reading.rotationYDegreesPerSecond *
          reading.rotationYDegreesPerSecond +
      reading.rotationZDegreesPerSecond *
          reading.rotationZDegreesPerSecond;
  motionWindow[motionWindowIndex].accelerationMagnitudeG = totalG;
  motionWindow[motionWindowIndex].gyroEnergy = gyroEnergy;
  motionWindow[motionWindowIndex].pitchDegrees = pitchDegrees;
  motionWindowIndex = (motionWindowIndex + 1) % MOTION_WINDOW_SAMPLES;
  if (motionWindowCount < MOTION_WINDOW_SAMPLES) ++motionWindowCount;

  if (motionWindowCount == MOTION_WINDOW_SAMPLES &&
      millis() - lastMotionLogAt >= 1000) {
    const MotionFeatures features =
        extractMotionFeatures(motionWindow, motionWindowIndex);
    if (activeMotionLabel == MotionDataLabel::None) {
      Serial.printf(
          "[Motion] class=%s std_acc=%.3f g gyro_energy=%.1f dps^2 "
          "delta_pitch=%.1f deg peak_to_peak=%.2f g\n",
          classifyMotion(features), features.stdAccG, features.gyroEnergy,
          features.deltaPitchDegrees, features.peakToPeakG);
    } else {
      char dataRow[128];
      snprintf(dataRow, sizeof(dataRow),
               "DATA,%lu,%s,%s,%.3f,%.1f,%.1f,%.2f",
               static_cast<unsigned long>(millis()),
               motionDataLabelName(activeMotionLabel),
               classifyMotion(features), features.stdAccG,
               features.gyroEnergy, features.deltaPitchDegrees,
               features.peakToPeakG);
      logMessage(String(dataRow));
    }
    lastMotionLogAt = millis();
  }

  if (totalG > FALL_IMPACT_G) {
    if (consecutiveImpactSamples < FALL_IMPACT_CONFIRM_SAMPLES) {
      ++consecutiveImpactSamples;
    }
  } else {
    consecutiveImpactSamples = 0;
  }
  if (millis() >= 3000 && consecutiveImpactSamples >= FALL_IMPACT_CONFIRM_SAMPLES) {
    bool expected = false;
    if (alarmTriggered.compare_exchange_strong(expected, true)) {
      alarmStartedAt.store(millis());
      pendingSensorFallNotice.store(true);
    }
  }
}
TaskHandle_t sensorTaskHandle = nullptr;
void mpuSensorTask(void*) {
  TickType_t nextSampleAt = xTaskGetTickCount();
  const TickType_t sampleInterval = pdMS_TO_TICKS(MPU_SAMPLE_INTERVAL_MS);
  for (;;) {
    readFallSensor();
    vTaskDelayUntil(&nextSampleAt, sampleInterval);
  }
}

void processAlarmControls() {
  if (pendingSosCommand.exchange(false)) {
    triggerAlarm("收到 SOS 指令");
  }
  if (pendingClearCommand.exchange(false)) {
    clearAlarm("收到解除指令");
  }

  const bool rawButtonState = digitalRead(CLEAR_BUTTON_PIN);
  if (rawButtonState != lastRawButtonState) {
    lastRawButtonState = rawButtonState;
    buttonDebounceStartedAt = millis();
  }
  if (millis() - buttonDebounceStartedAt >= 20 &&
      stableButtonState != rawButtonState) {
    stableButtonState = rawButtonState;
    if (stableButtonState == LOW) {
clearAlarm("實體按鈕");
}
}
}
void beginBuzzerSignal(BuzzerSignal signal) {
if (alarmTriggered.load()) return;
buzzerSignal = signal;
buzzerSignalStep = 0;
buzzerSignalStepStartedAt = millis();
digitalWrite(BUZZER_PIN, HIGH);
}
void updateBuzzerSignal() {
  if (buzzerSignal == BuzzerSignal::None) {
    digitalWrite(BUZZER_PIN, LOW);
    return;
  }

  const bool isGpsSignal = buzzerSignal == BuzzerSignal::GpsAcquired;
  const bool isWifiSignal = buzzerSignal == BuzzerSignal::WifiConnected;
  const bool isCaptureComplete =
      buzzerSignal == BuzzerSignal::DataCaptureComplete;
  const unsigned long stepDuration =
      isWifiSignal ? 120
                   : isGpsSignal ? 80 : isCaptureComplete ? 220 : 150;
  const uint8_t stepCount =
      isWifiSignal ? 6 : isCaptureComplete ? 1 : 3;
  if (millis() - buzzerSignalStepStartedAt >= stepDuration) {
    ++buzzerSignalStep;
    buzzerSignalStepStartedAt = millis();
    if (buzzerSignalStep >= stepCount) {
      buzzerSignal = BuzzerSignal::None;
      digitalWrite(BUZZER_PIN, LOW);
      return;
    }
  }
  const bool buzzerOn = (buzzerSignalStep % 2 == 0);
  digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);
}
void updateAlarmOutputs() {
if (!alarmTriggered.load()) {
digitalWrite(LED_A_PIN, LOW);
digitalWrite(LED_B_PIN, LOW);
updateBuzzerSignal();
return;
}
buzzerSignal = BuzzerSignal::None;
if ((millis() / 200) % 2 == 0) {
digitalWrite(LED_A_PIN, HIGH);
digitalWrite(LED_B_PIN, LOW);
} else {
digitalWrite(LED_A_PIN, LOW);
digitalWrite(LED_B_PIN, HIGH);
}
const unsigned long elapsed = millis() - alarmStartedAt.load();
const bool buzzerOn = elapsed < 1500 ||
(elapsed >= 2500 && elapsed < 3000) ||
(elapsed >= 3500 && elapsed < 4000);
digitalWrite(BUZZER_PIN, buzzerOn ? HIGH : LOW);
if (elapsed >= 5000) alarmStartedAt.store(millis());
}
bool isGpsUiScene(OledScene scene) {
switch (scene) {
case OledScene::Startup:
case OledScene::GpsSearching:
case OledScene::GpsFixProgress:
case OledScene::MapLoading:
case OledScene::MapDisplay:
case OledScene::MapUnavailable:
return true;
default:
return false;
}
}
void setOledScene(OledScene scene, unsigned long holdMs = 0) {
if (gpsUiActive && !isGpsUiScene(scene)) return;
if (oledScene != scene) {
oledScene = scene;
oledSceneStartedAt = millis();
}
oledSceneHoldUntil = holdMs > 0 ? millis() + holdMs : 0;
}
TftDisplay::FrameState currentOledFrameState() {
const bool wifiConnected = WiFi.status() == WL_CONNECTED;
const bool gpsFix = currentGpsFix();
const GpsReading location = getGpsReading();
TftDisplay::FrameState state;
state.alarmTriggered = alarmTriggered.load();
state.wifiConnected = wifiConnected;
state.wifiConfigured = SMART_FALL_WIFI_SSID[0] != '\0' &&
                       SMART_FALL_WIFI_PASSWORD[0] != '\0';
state.wifiConnectionLost = wifiConnectionLost;
state.rssi = wifiConnected ? WiFi.RSSI() : 0;
state.timeSynchronized = timeWasSynchronized;
state.gpsFix = gpsFix;
state.gpsAgeMs = gps.location.age();
state.latitude = location.latitude;
state.longitude = location.longitude;
const TftDisplay::WeatherData weather = getWeatherReading();
state.weather = weather;
state.weatherFetchFailed = weatherFetchFailed.load();
state.weatherErrorCode = weatherLastErrorCode.load();
state.weatherFailureStage = weatherFailureStage.load();
state.mapMagnification = mapMagnification;
state.commandText = oledCommand;
return state;
}
void drawOledScene(bool force = false) {
const unsigned long now = millis();
if (oledSceneHoldUntil != 0 &&
static_cast<long>(now - oledSceneHoldUntil) >= 0) {
oledScene = oledReturnScene;
oledSceneStartedAt = now;
oledSceneHoldUntil = 0;
}
TftDisplay::draw(oledScene, oledSceneStartedAt, gpsSearchStartedAt,
currentOledFrameState(), force);
}
bool hardwareGpsFix() {
return gps.location.isValid() && gps.location.age() < 30000;
}
bool currentGpsFix() {
return hardwareGpsFix();
}
void refreshGpsReading() {
GpsReading reading = getGpsReading();
reading.valid = hardwareGpsFix();
if (reading.valid) {
reading.latitude = gps.location.lat();
reading.longitude = gps.location.lng();
}
setGpsReading(reading);
}
void readGpsReceiver() {
while (Serial2.available() > 0) {
gps.encode(static_cast<char>(Serial2.read()));
}
refreshGpsReading();
}
void updateGpsUi() {
const unsigned long now = millis();
switch (oledScene) {
case OledScene::Startup:
if (now - oledSceneStartedAt >=
SPLASH_WALK_IN_MS + SPLASH_WALK_IN_PLACE_MS +
SPLASH_WALK_OUT_MS + DISPLAY_FRAME_INTERVAL_MS) {
gpsSearchStartedAt = now;
setOledScene(OledScene::GpsSearching);
}
break;
case OledScene::GpsSearching:
if (!currentGpsFix() ||
now - gpsSearchStartedAt < 1500) {
gpsFixBeepStarted = false;
} else if (!gpsFixBeepStarted) {
beginBuzzerSignal(BuzzerSignal::GpsAcquired);
gpsFixBeepStarted = true;
} else if (buzzerSignal == BuzzerSignal::None) {
gpsFixBeepStarted = false;
setOledScene(OledScene::GpsFixProgress);
}
break;
case OledScene::GpsFixProgress:
  if (now - oledSceneStartedAt >=
      GPS_FIX_PROGRESS_MS + DISPLAY_FRAME_INTERVAL_MS) {
    gpsUiActive = false;
    gpsStartupHomePending = true;
    setOledScene(OledScene::Home);
  }
  break;
default:
break;
}
}
void showOledSceneImmediately() {
drawOledScene(true);
}
bool wifiCredentialsConfigured() {
return SMART_FALL_WIFI_SSID[0] != '\0' &&
SMART_FALL_WIFI_PASSWORD[0] != '\0';
}
bool aioCredentialsConfigured() {
return SMART_FALL_AIO_USERNAME[0] != '\0' &&
SMART_FALL_AIO_KEY[0] != '\0';
}
const char* wifiStatusDescription(wl_status_t status) {
  switch (status) {
    case WL_IDLE_STATUS: return "已連接基地台，等待 DHCP";
    case WL_NO_SSID_AVAIL: return "找不到指定的 Wi-Fi 名稱";
    case WL_SCAN_COMPLETED: return "Wi-Fi 掃描完成";
    case WL_CONNECTED: return "Wi-Fi 已連線";
    case WL_CONNECT_FAILED: return "連線失敗，請檢查密碼及路由器設定";
    case WL_CONNECTION_LOST: return "與基地台連線中斷";
    case WL_DISCONNECTED: return "尚未連線";
    case WL_NO_SHIELD: return "Wi-Fi 狀態尚未初始化";
    default: return "未知 Wi-Fi 狀態";
  }
}
void startWifi(bool restartInterface = false) {
  if (!wifiCredentialsConfigured()) {
    setOledScene(OledScene::WifiNotConfigured);
    logMessage(F("Wi-Fi 尚未設定：請在 include/secrets.h 填入熱點名稱與密碼。"));
    return;
  }
  reportMemorySnapshot("before Wi-Fi startup");
  setOledScene(OledScene::WifiConnecting);
  if (restartInterface && WiFi.getMode() != WIFI_MODE_NULL &&
      !WiFi.mode(WIFI_OFF)) {
    logMessage(F("Wi-Fi 介面關閉失敗，稍後重試。"));
    return;
  }
    if (sensorTaskHandle != nullptr) vTaskSuspend(sensorTaskHandle);  // 暫停感測器 I2C，避開 Wi-Fi 初始化與電流尖峰
  if (!WiFi.mode(WIFI_STA)) {
    if (sensorTaskHandle != nullptr) vTaskResume(sensorTaskHandle);
    logMessage(F("Wi-Fi STA 模式啟動失敗，稍後重試。"));
    return;
  }
  reportMemorySnapshot("after Wi-Fi STA mode");
  delay(150);  // 讓電源電容與 NVS 校準在射頻啟動前穩定
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // 進一步降低射頻啟動瞬間電流峰值，手機熱點在旁邊訊號依然穩定
  WiFi.setHostname("ESP32_Fall_Monitor");
  WiFi.persistent(false);
  WiFi.setSleep(true);
  WiFi.setAutoReconnect(true);
  Serial.printf("開始 Wi-Fi 連線前記憶體：free=%u B, min=%u B\n",
                static_cast<unsigned>(ESP.getFreeHeap()),
                static_cast<unsigned>(ESP.getMinFreeHeap()));
  const wl_status_t beginStatus =
      WiFi.begin(SMART_FALL_WIFI_SSID, SMART_FALL_WIFI_PASSWORD);
  reportMemorySnapshot("after WiFi.begin");
  logMessage("已啟動 Wi-Fi 連線流程；模式：" +
             String(static_cast<int>(WiFi.getMode())) +
             "，begin 狀態碼：" +
             String(static_cast<int>(beginStatus)));
  if (sensorTaskHandle != nullptr) vTaskResume(sensorTaskHandle);
}

bool syncHttpFallbackTime() {
  if (WiFi.status() != WL_CONNECTED) return false;
  HTTPClient http;
  const char* headerKeys[] = {"Date"};
  http.begin("http://gstatic.com");
  http.collectHeaders(headerKeys, 1);
  http.setTimeout(2500);
  int code = http.GET();
  if (code > 0 && http.hasHeader("Date")) {
    String dateStr = http.header("Date");
    struct tm tm = {};
    if (strptime(dateStr.c_str(), "%a, %d %b %Y %H:%M:%S", &tm) != nullptr) {
      setenv("TZ", "UTC0", 1);
      tzset();
      time_t utcTime = mktime(&tm);
      setenv("TZ", "CST-8", 1);
      tzset();
      struct timeval tv = {.tv_sec = utcTime, .tv_usec = 0};
      settimeofday(&tv, nullptr);
      http.end();
      Serial.println(F("HTTP 備援校時成功（台灣時間 UTC+8）！"));
      return true;
    }
  }
  http.end();
  return false;
}

bool synchronizeClock() {
  if (timeWasSynchronized) {
    weatherTimeReady.store(true);
    return true;
  }
  if (!timeSyncStarted) {
    timeSyncStarted = true;
    timeSyncStartedAt = millis();
    setOledScene(OledScene::TimeSyncing);
    configTzTime("CST-8", "pool.ntp.org", "time.nist.gov", "https://cloudflare.com");
  }
  struct tm timeInfo;
  if (getLocalTime(&timeInfo, 0)) {
    timeWasSynchronized = true;
    weatherTimeReady.store(true);
    timeSyncStarted = false;
    timeSyncFailed = false;
    logMessage(F("網路時間同步成功。"));
    return true;
  }
  if (millis() - timeSyncStartedAt >= 3500 && syncHttpFallbackTime()) {
    timeWasSynchronized = true;
    weatherTimeReady.store(true);
    timeSyncStarted = false;
    timeSyncFailed = false;
    return true;
  }

if (millis() - timeSyncStartedAt >= 10000) {
timeSyncStarted = false;
timeSyncFailed = true;
lastTimeSyncFailure = millis();
setOledScene(OledScene::TimeSyncFailed, DISPLAY_TRANSIENT_SCENE_MS);
oledReturnScene = OledScene::WifiOnline;
logMessage(F("網路時間同步失敗；稍後再試，暫不連線雲端。"));
}
return false;
}
void reportWifiStatus() {
if (!wifiStartupStarted.load()) return;
const wl_status_t status = WiFi.status();
if (status == WL_CONNECTED) {
if (!wifiWasConnected) {
wifiWasConnected = true;
wifiConnectionLost = false;
timeWasSynchronized = false;
weatherTimeReady.store(false);
weatherFetchFailed.store(false);
weatherLastErrorCode.store(0);
weatherFailureStage.store(TftDisplay::WeatherFailureStage::None);
timeSyncStarted = false;
timeSyncFailed = false;
setOledScene(OledScene::WifiOnline);
logMessage(F("Wi-Fi 連線成功。"));
logMessage("IP 位址：" + WiFi.localIP().toString());
logMessage("訊號強度：" + String(WiFi.RSSI()) + " dBm");
reportMemorySnapshot("Wi-Fi connected");
}
return;
}
if (wifiWasConnected) {
wifiWasConnected = false;
wifiConnectionLost = true;
timeWasSynchronized = false;
weatherTimeReady.store(false);
weatherFetchFailed.store(false);
weatherLastErrorCode.store(0);
weatherFailureStage.store(TftDisplay::WeatherFailureStage::None);
timeSyncStarted = false;
timeSyncFailed = false;
oledReturnScene = OledScene::WifiConnecting;
setOledScene(OledScene::WifiOffline, 1400);
logMessage(F("Wi-Fi 連線中斷，ESP32 正在嘗試重新連線。"));
} else if (WiFi.getMode() != WIFI_MODE_NULL &&
oledScene != OledScene::WifiNotConfigured &&
oledScene != OledScene::WifiOffline) {
setOledScene(OledScene::WifiConnecting);
}
if (millis() - lastWifiStatusReport >= 10000) {
lastWifiStatusReport = millis();
logMessage("Wi-Fi 尚未連線：" + String(wifiStatusDescription(status)) +
           " (狀態碼：" + String(static_cast<int>(status)) + ")");
if (WiFi.getMode() == WIFI_MODE_NULL) {
  logMessage(F("偵測到 Wi-Fi STA 已停止，執行介面重啟後重試。"));
  startWifi(true);
} else if (status == WL_NO_SSID_AVAIL || status == WL_CONNECT_FAILED ||
    status == WL_CONNECTION_LOST) {
WiFi.disconnect(false, false);
WiFi.begin(SMART_FALL_WIFI_SSID, SMART_FALL_WIFI_PASSWORD);
} else if (status == WL_DISCONNECTED) {
WiFi.reconnect();
}
}
}
void onMqttMessage(char* topic, byte* payload, unsigned int length) {
String command;
command.reserve(length);
for (unsigned int index = 0; index < length; ++index) {
command += static_cast<char>(payload[index]);
}
logMessage("收到雲端指令 " + String(topic) + "：" + command);
if (command == "SOS" || command == "CLEAR") {
command.toCharArray(oledCommand, sizeof(oledCommand));
oledReturnScene = mqttClient.connected() ? OledScene::CloudOnline
: OledScene::WifiOnline;
setOledScene(OledScene::CommandReceived, 3000);
if (command == "SOS") {
pendingSosCommand.store(true);
} else {
pendingClearCommand.store(true);
}
}
}
bool connectAio() {
if (!aioCredentialsConfigured()) {
if (!aioSetupNoticeShown) {
aioSetupNoticeShown = true;
setOledScene(OledScene::CloudNotConfigured);
}
logMessage(F("Adafruit IO 尚未設定：請在 include/secrets.h 填入帳號與 AIO Key。"));
return false;
}
if (!timeWasSynchronized) return false;
if (weatherRequestInProgress.load()) return false;
const String clientId = String("SmartFall-") + String(ESP.getEfuseMac(), HEX);
setOledScene(OledScene::CloudConnecting);
logMessage(F("正在連線 Adafruit IO..."));
HttpsRequestLock::Guard httpsLock(pdMS_TO_TICKS(0));
if (!httpsLock.locked()) {
  logMessage(F("[HTTPS] Could not acquire request lock for Adafruit IO."));
  return false;
}
const bool connected = mqttClient.connect(
    clientId.c_str(), SMART_FALL_AIO_USERNAME, SMART_FALL_AIO_KEY);
if (!connected) {
oledReturnScene = OledScene::WifiOnline;
setOledScene(OledScene::CloudError, DISPLAY_TRANSIENT_SCENE_MS);
logMessage("Adafruit IO 連線失敗，狀態碼：" + String(mqttClient.state()));
return false;
}
const String commandTopic =
String(SMART_FALL_AIO_USERNAME) + "/feeds/fall-command";
if (!mqttClient.subscribe(commandTopic.c_str())) {
logMessage(F("雲端指令 feed 訂閱失敗。"));
}
setOledScene(OledScene::CloudOnline);
logMessage(F("Adafruit IO 已連線。"));
return true;
}
bool publishAioValue(const char* feed, const char* label, const char* value) {
const String topic = String(SMART_FALL_AIO_USERNAME) + "/feeds/" + feed;
if (!mqttClient.publish(topic.c_str(), value)) {
mqttClient.disconnect();
lastMqttAttempt = millis();
Serial.printf("[AIO] Publish failed (%s); connection closed for retry.\n",
              label);
return false;
}
logMessage(String("已上傳 ") + label + " = " + value);
return true;
}
void publishDeviceData() {
  if (weatherRequestInProgress.load()) {
    return;
  }
  if (!aioCredentialsConfigured()) {
    if (!aioSetupNoticeShown) {
      aioSetupNoticeShown = true;
      setOledScene(OledScene::CloudNotConfigured);
      logMessage(F("Adafruit IO 尚未設定：請在 include/secrets.h 填入帳號與 AIO Key。"));
    }
    return;
  }
  if (!mqttClient.connected()) {
    if (millis() - lastMqttAttempt < AIO_RETRY_INTERVAL_MS) return;
    lastMqttAttempt = millis();
    connectAio();
    return;
  }
  HttpsRequestLock::Guard httpsLock(pdMS_TO_TICKS(0));
  if (!httpsLock.locked() || weatherRequestInProgress.load()) return;
  if (!mqttClient.loop()) {
    if (mqttClient.connected()) mqttClient.disconnect();
    lastMqttAttempt = millis();
    Serial.println(F("[AIO] MQTT loop failed; reconnect will be retried."));
    return;
  }

  static uint8_t publishStep = 0;
  static bool cycleSuccess = true;
  if (millis() - lastAioPublish < 2000) return;
  lastAioPublish = millis();

  const bool gpsValid = currentGpsFix();
  bool stepOk = true;

  switch (publishStep) {
    case 0: {
      cycleSuccess = true;
      const String latitude = gpsValid ? String(currentLatitude, 6) : "0";
      stepOk = publishAioValue("fall-latitude", "跌倒緯度", latitude.c_str());
      break;
    }
    case 1: {
      const String longitude = gpsValid ? String(currentLongitude, 6) : "0";
      stepOk = publishAioValue("fall-longitude", "跌倒經度", longitude.c_str());
      break;
    }
    case 2:
      stepOk = publishAioValue("fall-gps-valid", "定位有效", gpsValid ? "1" : "0");
      break;
    case 3:
      stepOk = publishAioValue("fall-alarm", "跌倒警報", alarmTriggered.load() ? "1" : "0");
      break;
    case 4:
      if (mpuReady.load()) {
        const MpuReading reading = getMpuReading();
        stepOk = publishAioValue("fall-accel-x-g", "X 軸加速度", String(reading.accelerationXG, 3).c_str());
      }
      break;
    case 5:
      if (mpuReady.load()) {
        const MpuReading reading = getMpuReading();
        stepOk = publishAioValue("fall-accel-y-g", "Y 軸加速度", String(reading.accelerationYG, 3).c_str());
      }
      break;
    case 6:
      if (mpuReady.load()) {
        const MpuReading reading = getMpuReading();
        stepOk = publishAioValue("fall-accel-z-g", "Z 軸加速度", String(reading.accelerationZG, 3).c_str());
      }
      break;
  }

  cycleSuccess &= stepOk;
  ++publishStep;

  if (publishStep >= 7) {
    publishStep = 0;
    if (cycleSuccess) {
      logMessage(F("即時裝置資料已分批完成一輪上傳。"));
    } else {
      oledReturnScene = OledScene::CloudOnline;
      setOledScene(OledScene::CloudError, DISPLAY_TRANSIENT_SCENE_MS);
    }
  }
}

namespace {

uint8_t wifiTestBeepsRemaining = 0;
bool wifiTestBuzzerOn = false;
unsigned long wifiTestBeepChangedAt = 0;
bool wifiTestBeepsPending = false;
bool wifiTestHomeReady = false;
bool wifiTestTimeSyncStarted = false;
bool wifiTestTimeSynchronized = false;
bool wifiTestTimeHasEverSynchronized = false;
TftDisplay::AlarmSchedule wifiTestAlarms[TftDisplay::ALARM_COUNT];
TftDisplay::AlarmSchedule wifiTestAlarmDraft;
uint8_t wifiTestAlarmSelection = 0;
uint8_t wifiTestAlarmEditField = 0;
bool wifiTestAlarmEditInvalid = false;
bool wifiTestAlarmRinging = false;
bool wifiTestAlarmBuzzerOn = false;
uint8_t wifiTestAlarmBeepsRemaining = 0;
TftDisplay::AlarmDialog wifiTestAlarmDialog = TftDisplay::AlarmDialog::None;
uint8_t wifiTestAlarmDialogSelection = 0;
bool wifiTestAlarmDialogClosing = false;
unsigned long wifiTestAlarmDialogStartedAt = 0;
enum class WifiTestAlarmDialogAction : uint8_t {
  None,
  Snooze,
  Dismiss,
  Delete,
  CancelDelete
};
WifiTestAlarmDialogAction wifiTestAlarmDialogAction =
    WifiTestAlarmDialogAction::None;
bool wifiTestLegacyAlarmPending = false;
uint8_t wifiTestLegacyAlarmHour = 7;
uint8_t wifiTestLegacyAlarmMinute = 0;
bool wifiTestLegacyAlarmEnabled = false;
unsigned long wifiTestAlarmBeepChangedAt = 0;
unsigned long wifiTestViewStartedAt = 0;
uint8_t wifiTestMenuSelection = 0;
uint8_t wifiTestLanguageSelection = 0;
uint8_t wifiTestLanguageConfirmSelection = 0;
bool forceWifiTestRedraw = false;
enum class WifiTestView : uint8_t {
  Connecting,
  Home,
  Menu,
  Weather,
  Alarm,
  AlarmEditor,
  Language,
  LanguageConfirm
};
WifiTestView wifiTestView = WifiTestView::Connecting;
constexpr uint8_t WIFI_TEST_MENU_ITEM_COUNT = 3;
constexpr uint8_t WIFI_TEST_ALARM_COUNT = TftDisplay::ALARM_COUNT;
TftDisplay::WeatherPage wifiTestWeatherPage =
    TftDisplay::WeatherPage::Current;

uint8_t daysInMonth(uint16_t year, uint8_t month) {
  static const uint8_t DAYS[] = {31, 28, 31, 30, 31, 30,
                                 31, 31, 30, 31, 30, 31};
  if (month < 1 || month > 12) return 0;
  if (month == 2 && (year % 400 == 0 || (year % 4 == 0 && year % 100 != 0))) {
    return 29;
  }
  return DAYS[month - 1];
}

bool validAlarmSchedule(const TftDisplay::AlarmSchedule &alarm) {
  return alarm.year >= 2020 && alarm.year <= 2099 && alarm.month >= 1 &&
         alarm.month <= 12 && alarm.day >= 1 &&
         alarm.day <= daysInMonth(alarm.year, alarm.month) && alarm.hour < 24 &&
         alarm.minute < 60 && alarm.second < 60;
}

void alarmPreferenceKey(char *key, size_t keySize, uint8_t index,
                        char suffix) {
  snprintf(key, keySize, "a%u%c", static_cast<unsigned>(index), suffix);
}

void saveWifiTestAlarm(uint8_t index) {
  if (index >= WIFI_TEST_ALARM_COUNT) {
    Serial.printf("Rejected invalid alarm slot %u.\n",
                  static_cast<unsigned>(index));
    return;
  }
  Preferences preferences;
  if (!preferences.begin("smartfall", false)) {
    Serial.println(F("Could not open alarm preferences for writing."));
    return;
  }
  const TftDisplay::AlarmSchedule &alarm = wifiTestAlarms[index];
  bool writeFailed = false;
  char key[5];
  alarmPreferenceKey(key, sizeof(key), index, 'e');
  writeFailed = preferences.putBool(key, false) != 1;
  alarmPreferenceKey(key, sizeof(key), index, 'y');
  writeFailed |= preferences.putUShort(key, alarm.year) != 2;
  alarmPreferenceKey(key, sizeof(key), index, 'm');
  writeFailed |= preferences.putUChar(key, alarm.month) != 1;
  alarmPreferenceKey(key, sizeof(key), index, 'd');
  writeFailed |= preferences.putUChar(key, alarm.day) != 1;
  alarmPreferenceKey(key, sizeof(key), index, 'h');
  writeFailed |= preferences.putUChar(key, alarm.hour) != 1;
  alarmPreferenceKey(key, sizeof(key), index, 'n');
  writeFailed |= preferences.putUChar(key, alarm.minute) != 1;
  alarmPreferenceKey(key, sizeof(key), index, 's');
  writeFailed |= preferences.putUChar(key, alarm.second) != 1;
  alarmPreferenceKey(key, sizeof(key), index, 'c');
  writeFailed |= preferences.putBool(key, alarm.configured) != 1;
  if (!writeFailed) {
    alarmPreferenceKey(key, sizeof(key), index, 'e');
    writeFailed = preferences.putBool(key, alarm.enabled) != 1;
  }
  preferences.end();
  if (writeFailed) {
    Serial.println(F("Could not persist one or more alarm schedules."));
  }
}

void loadWifiTestAlarms() {
  Preferences preferences;
  if (!preferences.begin("smartfall", true)) {
    Serial.println(F("Could not open alarm preferences; using empty list."));
    return;
  }
  bool hasSavedSchedules = false;
  char key[5];
  for (uint8_t index = 0; index < WIFI_TEST_ALARM_COUNT; ++index) {
    TftDisplay::AlarmSchedule &alarm = wifiTestAlarms[index];
    alarmPreferenceKey(key, sizeof(key), index, 'c');
    const bool hasRecord = preferences.isKey(key);
    hasSavedSchedules = hasSavedSchedules || hasRecord;
    alarm.configured = preferences.getBool(key, false);
    alarmPreferenceKey(key, sizeof(key), index, 'e');
    alarm.enabled = preferences.getBool(key, false);
    alarmPreferenceKey(key, sizeof(key), index, 'y');
    alarm.year = preferences.getUShort(key, 2026);
    alarmPreferenceKey(key, sizeof(key), index, 'm');
    alarm.month = preferences.getUChar(key, 1);
    alarmPreferenceKey(key, sizeof(key), index, 'd');
    alarm.day = preferences.getUChar(key, 1);
    alarmPreferenceKey(key, sizeof(key), index, 'h');
    alarm.hour = preferences.getUChar(key, 7);
    alarmPreferenceKey(key, sizeof(key), index, 'n');
    alarm.minute = preferences.getUChar(key, 0);
    alarmPreferenceKey(key, sizeof(key), index, 's');
    alarm.second = preferences.getUChar(key, 0);
    if (alarm.configured && !validAlarmSchedule(alarm)) {
      Serial.printf("Ignoring invalid saved alarm slot %u.\n",
                    static_cast<unsigned>(index + 1));
      alarm = TftDisplay::AlarmSchedule();
    }
  }
  if (!hasSavedSchedules && preferences.isKey("alarmHour")) {
    wifiTestLegacyAlarmHour = preferences.getUChar("alarmHour", 7);
    wifiTestLegacyAlarmMinute = preferences.getUChar("alarmMinute", 0);
    wifiTestLegacyAlarmEnabled = preferences.getUChar("alarmEnabled", 0) == 1;
    wifiTestLegacyAlarmPending = wifiTestLegacyAlarmHour < 24 &&
                                 wifiTestLegacyAlarmMinute < 60;
  }
  preferences.end();
}

void migrateLegacyAlarmIfNeeded() {
  if (!wifiTestLegacyAlarmPending || !wifiTestTimeHasEverSynchronized) return;
  struct tm now;
  if (!getLocalTime(&now, 0)) return;

  struct tm scheduled = now;
  scheduled.tm_hour = wifiTestLegacyAlarmHour;
  scheduled.tm_min = wifiTestLegacyAlarmMinute;
  scheduled.tm_sec = 0;
  if (scheduled.tm_hour < now.tm_hour ||
      (scheduled.tm_hour == now.tm_hour &&
       scheduled.tm_min <= now.tm_min)) {
    ++scheduled.tm_mday;
  }
  const time_t scheduledEpoch = mktime(&scheduled);
  if (scheduledEpoch == static_cast<time_t>(-1)) {
    Serial.println(F("Could not migrate the previous alarm date."));
    wifiTestLegacyAlarmPending = false;
    return;
  }
  struct tm nextAlarm;
  if (localtime_r(&scheduledEpoch, &nextAlarm) == nullptr) {
    Serial.println(F("Could not resolve the previous alarm date."));
    wifiTestLegacyAlarmPending = false;
    return;
  }

  TftDisplay::AlarmSchedule &alarm = wifiTestAlarms[0];
  alarm.configured = true;
  alarm.enabled = wifiTestLegacyAlarmEnabled;
  alarm.year = static_cast<uint16_t>(nextAlarm.tm_year + 1900);
  alarm.month = static_cast<uint8_t>(nextAlarm.tm_mon + 1);
  alarm.day = static_cast<uint8_t>(nextAlarm.tm_mday);
  alarm.hour = wifiTestLegacyAlarmHour;
  alarm.minute = wifiTestLegacyAlarmMinute;
  alarm.second = 0;
  wifiTestLegacyAlarmPending = false;
  saveWifiTestAlarm(0);
  Serial.println(F("Migrated the previous alarm to its next date."));
}

bool alarmIsInFuture(const TftDisplay::AlarmSchedule &alarm) {
  if (!wifiTestTimeHasEverSynchronized) return false;
  struct tm now;
  if (!getLocalTime(&now, 0)) return false;
  if (alarm.year != now.tm_year + 1900) return alarm.year > now.tm_year + 1900;
  if (alarm.month != now.tm_mon + 1) return alarm.month > now.tm_mon + 1;
  if (alarm.day != now.tm_mday) return alarm.day > now.tm_mday;
  if (alarm.hour != now.tm_hour) return alarm.hour > now.tm_hour;
  if (alarm.minute != now.tm_min) return alarm.minute > now.tm_min;
  return alarm.second > now.tm_sec;
}

void beginWifiTestAlarmEdit() {
  wifiTestAlarmDraft = wifiTestAlarms[wifiTestAlarmSelection];
  if (!wifiTestAlarmDraft.configured) {
    wifiTestAlarmDraft = TftDisplay::AlarmSchedule();
    wifiTestAlarmDraft.configured = true;
    wifiTestAlarmDraft.enabled = true;
    struct tm now;
    if (wifiTestTimeHasEverSynchronized && getLocalTime(&now, 0)) {
      wifiTestAlarmDraft.year = static_cast<uint16_t>(now.tm_year + 1900);
      wifiTestAlarmDraft.month = static_cast<uint8_t>(now.tm_mon + 1);
      wifiTestAlarmDraft.day = static_cast<uint8_t>(now.tm_mday);
      wifiTestAlarmDraft.hour = static_cast<uint8_t>((now.tm_hour + 1) % 24);
      if (wifiTestAlarmDraft.hour <= now.tm_hour) {
        ++wifiTestAlarmDraft.day;
        if (wifiTestAlarmDraft.day >
            daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month)) {
          wifiTestAlarmDraft.day = 1;
          if (++wifiTestAlarmDraft.month > 12) {
            wifiTestAlarmDraft.month = 1;
            ++wifiTestAlarmDraft.year;
          }
        }
      }
    } else {
      wifiTestAlarmDraft.year = 2026;
      wifiTestAlarmDraft.month = 1;
      wifiTestAlarmDraft.day = 1;
    }
  }
  wifiTestAlarmEditField = 0;
  wifiTestAlarmEditInvalid = false;
  wifiTestView = WifiTestView::AlarmEditor;
  wifiTestViewStartedAt = millis();
  forceWifiTestRedraw = true;
}

void incrementWifiTestAlarmField() {
  switch (wifiTestAlarmEditField) {
    case 0:
      wifiTestAlarmDraft.year =
          wifiTestAlarmDraft.year >= 2099 ? 2020 : wifiTestAlarmDraft.year + 1;
      if (wifiTestAlarmDraft.day >
          daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month)) {
        wifiTestAlarmDraft.day =
            daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month);
      }
      break;
    case 1:
      wifiTestAlarmDraft.month =
          wifiTestAlarmDraft.month >= 12 ? 1 : wifiTestAlarmDraft.month + 1;
      if (wifiTestAlarmDraft.day >
          daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month)) {
        wifiTestAlarmDraft.day =
            daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month);
      }
      break;
    case 2:
      wifiTestAlarmDraft.day =
          wifiTestAlarmDraft.day >=
                  daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month)
              ? 1
              : wifiTestAlarmDraft.day + 1;
      break;
    case 3:
      wifiTestAlarmDraft.hour = (wifiTestAlarmDraft.hour + 1) % 24;
      break;
    case 4:
      wifiTestAlarmDraft.minute = (wifiTestAlarmDraft.minute + 1) % 60;
      break;
    case 5:
      wifiTestAlarmDraft.second = (wifiTestAlarmDraft.second + 1) % 60;
      break;
    default:
      return;
  }
  wifiTestAlarmEditInvalid = false;
}

void decrementWifiTestAlarmField() {
  switch (wifiTestAlarmEditField) {
    case 0:
      wifiTestAlarmDraft.year =
          wifiTestAlarmDraft.year <= 2020 ? 2099 : wifiTestAlarmDraft.year - 1;
      if (wifiTestAlarmDraft.day >
          daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month)) {
        wifiTestAlarmDraft.day =
            daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month);
      }
      break;
    case 1:
      wifiTestAlarmDraft.month =
          wifiTestAlarmDraft.month <= 1 ? 12 : wifiTestAlarmDraft.month - 1;
      if (wifiTestAlarmDraft.day >
          daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month)) {
        wifiTestAlarmDraft.day =
            daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month);
      }
      break;
    case 2:
      wifiTestAlarmDraft.day =
          wifiTestAlarmDraft.day <= 1
              ? daysInMonth(wifiTestAlarmDraft.year, wifiTestAlarmDraft.month)
              : wifiTestAlarmDraft.day - 1;
      break;
    case 3:
      wifiTestAlarmDraft.hour =
          wifiTestAlarmDraft.hour == 0 ? 23 : wifiTestAlarmDraft.hour - 1;
      break;
    case 4:
      wifiTestAlarmDraft.minute =
          wifiTestAlarmDraft.minute == 0 ? 59 : wifiTestAlarmDraft.minute - 1;
      break;
    case 5:
      wifiTestAlarmDraft.second =
          wifiTestAlarmDraft.second == 0 ? 59 : wifiTestAlarmDraft.second - 1;
      break;
    default:
      return;
  }
  wifiTestAlarmEditInvalid = false;
}

void confirmWifiTestAlarmField() {
  if (wifiTestAlarmEditField + 1 < 6) {
    ++wifiTestAlarmEditField;
    wifiTestAlarmEditInvalid = false;
    return;
  }
  if (!validAlarmSchedule(wifiTestAlarmDraft) ||
      !alarmIsInFuture(wifiTestAlarmDraft)) {
    wifiTestAlarmEditInvalid = true;
    Serial.println(F("Alarm date/time must be valid and in the future."));
    return;
  }
  wifiTestAlarms[wifiTestAlarmSelection] = wifiTestAlarmDraft;
  saveWifiTestAlarm(wifiTestAlarmSelection);
  wifiTestAlarmEditInvalid = false;
  wifiTestView = WifiTestView::Alarm;
  wifiTestViewStartedAt = millis();
  Serial.printf("Saved one-time alarm slot %u.\n",
                static_cast<unsigned>(wifiTestAlarmSelection + 1));
}

void openWifiTestAlarmDialog(TftDisplay::AlarmDialog dialog,
                             uint8_t initialSelection) {
  wifiTestAlarmDialog = dialog;
  wifiTestAlarmDialogSelection = initialSelection;
  wifiTestAlarmDialogClosing = false;
  wifiTestAlarmDialogAction = WifiTestAlarmDialogAction::None;
  wifiTestAlarmDialogStartedAt = millis();
  wifiTestViewStartedAt = wifiTestAlarmDialogStartedAt;
  forceWifiTestRedraw = true;
}

void closeWifiTestAlarmDialog(WifiTestAlarmDialogAction action) {
  if (wifiTestAlarmDialog == TftDisplay::AlarmDialog::None ||
      wifiTestAlarmDialogClosing) {
    return;
  }
  wifiTestAlarmDialogAction = action;
  wifiTestAlarmDialogClosing = true;
  wifiTestAlarmDialogStartedAt = millis();
  wifiTestViewStartedAt = wifiTestAlarmDialogStartedAt;
  wifiTestAlarmBuzzerOn = false;
  digitalWrite(BUZZER_PIN, LOW);
  forceWifiTestRedraw = true;
}

void finishWifiTestAlarmDialogAction() {
  const WifiTestAlarmDialogAction action = wifiTestAlarmDialogAction;
  if (action == WifiTestAlarmDialogAction::Snooze) {
    const time_t currentEpoch = time(nullptr);
    const time_t snoozeEpoch = currentEpoch + 5 * 60;
    struct tm snoozeTime;
    if (currentEpoch <= 0 || snoozeEpoch <= currentEpoch ||
        localtime_r(&snoozeEpoch, &snoozeTime) == nullptr) {
      Serial.println(F("Could not calculate the five-minute snooze time."));
      wifiTestAlarmDialogClosing = false;
      wifiTestAlarmDialogAction = WifiTestAlarmDialogAction::None;
      wifiTestAlarmDialogStartedAt = millis();
      forceWifiTestRedraw = true;
      return;
    }
    TftDisplay::AlarmSchedule &alarm = wifiTestAlarms[wifiTestAlarmSelection];
    alarm.year = static_cast<uint16_t>(snoozeTime.tm_year + 1900);
    alarm.month = static_cast<uint8_t>(snoozeTime.tm_mon + 1);
    alarm.day = static_cast<uint8_t>(snoozeTime.tm_mday);
    alarm.hour = static_cast<uint8_t>(snoozeTime.tm_hour);
    alarm.minute = static_cast<uint8_t>(snoozeTime.tm_min);
    alarm.second = static_cast<uint8_t>(snoozeTime.tm_sec);
    alarm.configured = true;
    alarm.enabled = true;
    saveWifiTestAlarm(wifiTestAlarmSelection);
    Serial.println(F("Alarm snoozed for five minutes."));
  } else if (action == WifiTestAlarmDialogAction::Delete) {
    wifiTestAlarms[wifiTestAlarmSelection] = TftDisplay::AlarmSchedule();
    saveWifiTestAlarm(wifiTestAlarmSelection);
    wifiTestAlarmEditInvalid = false;
    Serial.printf("Deleted alarm slot %u.\n",
                  static_cast<unsigned>(wifiTestAlarmSelection + 1));
  } else if (action == WifiTestAlarmDialogAction::Dismiss) {
    Serial.println(F("Alarm dismissed."));
  }

  if (action == WifiTestAlarmDialogAction::Snooze ||
      action == WifiTestAlarmDialogAction::Dismiss) {
    wifiTestAlarmRinging = false;
    wifiTestAlarmBeepsRemaining = 0;
    wifiTestAlarmBuzzerOn = false;
    digitalWrite(BUZZER_PIN, LOW);
  }
  wifiTestAlarmDialog = TftDisplay::AlarmDialog::None;
  wifiTestAlarmDialogClosing = false;
  wifiTestAlarmDialogAction = WifiTestAlarmDialogAction::None;
  wifiTestViewStartedAt = millis();
  forceWifiTestRedraw = true;
}

void updateWifiTestAlarm() {
  if (wifiTestAlarmDialogClosing) {
    if (millis() - wifiTestAlarmDialogStartedAt >= 220) {
      finishWifiTestAlarmDialogAction();
    }
    return;
  }
  if (wifiTestAlarmRinging) {
    const unsigned long now = millis();
    if (wifiTestAlarmBeepsRemaining == 0) {
      constexpr unsigned long RING_PAUSE_MS = 900;
      if (now - wifiTestAlarmBeepChangedAt >= RING_PAUSE_MS) {
        wifiTestAlarmBeepsRemaining = 3;
        wifiTestAlarmBuzzerOn = true;
        wifiTestAlarmBeepChangedAt = now;
        digitalWrite(BUZZER_PIN, HIGH);
      }
      return;
    }
    const unsigned long pulseDuration = wifiTestAlarmBuzzerOn ? 140 : 120;
    if (now - wifiTestAlarmBeepChangedAt >= pulseDuration) {
      wifiTestAlarmBeepChangedAt = now;
      if (wifiTestAlarmBuzzerOn) {
        wifiTestAlarmBuzzerOn = false;
        --wifiTestAlarmBeepsRemaining;
      } else {
        wifiTestAlarmBuzzerOn = true;
      }
      digitalWrite(BUZZER_PIN, wifiTestAlarmBuzzerOn ? HIGH : LOW);
    }
    return;
  }
  if (!wifiTestTimeHasEverSynchronized) return;

  struct tm timeInfo;
  if (!getLocalTime(&timeInfo, 0)) return;
  struct tm currentLocal = timeInfo;
  const time_t currentEpoch = mktime(&currentLocal);
  if (currentEpoch == static_cast<time_t>(-1)) return;

  for (uint8_t index = 0; index < WIFI_TEST_ALARM_COUNT; ++index) {
    TftDisplay::AlarmSchedule &alarm = wifiTestAlarms[index];
    if (!alarm.configured || !alarm.enabled) continue;

    struct tm scheduled = timeInfo;
    scheduled.tm_year = alarm.year - 1900;
    scheduled.tm_mon = alarm.month - 1;
    scheduled.tm_mday = alarm.day;
    scheduled.tm_hour = alarm.hour;
    scheduled.tm_min = alarm.minute;
    scheduled.tm_sec = alarm.second;
    const time_t scheduledEpoch = mktime(&scheduled);
    if (scheduledEpoch == static_cast<time_t>(-1)) continue;
    const double secondsLate = difftime(currentEpoch, scheduledEpoch);
    if (secondsLate < 0 || secondsLate > 2) continue;

    alarm.enabled = false;
    saveWifiTestAlarm(index);
    wifiTestAlarmSelection = index;
    wifiTestAlarmRinging = true;
    wifiTestAlarmBuzzerOn = true;
    wifiTestAlarmBeepsRemaining = 3;
    wifiTestAlarmBeepChangedAt = millis();
    wifiTestAlarmDraft = TftDisplay::AlarmSchedule();
    wifiTestAlarmEditInvalid = false;
    wifiTestView = WifiTestView::Alarm;
    wifiTestViewStartedAt = millis();
    openWifiTestAlarmDialog(TftDisplay::AlarmDialog::RingingAction, 0);
    digitalWrite(BUZZER_PIN, HIGH);
    Serial.printf("One-time alarm %u is ringing.\n",
                  static_cast<unsigned>(index + 1));
    forceWifiTestRedraw = true;
    return;
  }
}

const char* wifiTestStatusText(wl_status_t status) {
  switch (status) {
    case WL_NO_SSID_AVAIL: return "SSID NOT FOUND";
    case WL_CONNECT_FAILED: return "CONNECT FAILED";
    case WL_CONNECTION_LOST: return "CONNECTION LOST";
    case WL_DISCONNECTED: return "DISCONNECTED";
    default: return "CONNECTING...";
  }
}

void startWifiTestBeeps() {
  wifiTestBeepsRemaining = 3;
  wifiTestBuzzerOn = true;
  wifiTestBeepChangedAt = millis() + 120;
  digitalWrite(BUZZER_PIN, HIGH);
}

void stopWifiTestBeeps() {
  wifiTestBeepsRemaining = 0;
  wifiTestBuzzerOn = false;
  digitalWrite(BUZZER_PIN, LOW);
}

void updateWifiTestBeeps() {
  if (wifiTestBeepsRemaining == 0 ||
      static_cast<long>(millis() - wifiTestBeepChangedAt) < 0) {
    return;
  }

  if (wifiTestBuzzerOn) {
    digitalWrite(BUZZER_PIN, LOW);
    wifiTestBuzzerOn = false;
    --wifiTestBeepsRemaining;
  } else {
    digitalWrite(BUZZER_PIN, HIGH);
    wifiTestBuzzerOn = true;
  }
  wifiTestBeepChangedAt = millis() + 120;
}

void handleWifiTestLongPress() {
  const WifiTestView previousView = wifiTestView;
  if (wifiTestAlarmDialog != TftDisplay::AlarmDialog::None ||
      wifiTestAlarmRinging) {
    return;
  }
  if (wifiTestView == WifiTestView::Home) {
    wifiTestView = WifiTestView::Menu;
  } else if (wifiTestView == WifiTestView::Weather) {
    wifiTestView = WifiTestView::Menu;
  } else if (wifiTestView == WifiTestView::Language) {
    wifiTestView = WifiTestView::Menu;
  } else if (wifiTestView == WifiTestView::LanguageConfirm) {
    wifiTestView = WifiTestView::Language;
  } else if (wifiTestView == WifiTestView::Alarm) {
    if (wifiTestAlarms[wifiTestAlarmSelection].configured) {
      openWifiTestAlarmDialog(TftDisplay::AlarmDialog::DeleteConfirm, 0);
      Serial.println(F("Long press: confirm deleting the selected alarm."));
      return;
    }
    wifiTestView = WifiTestView::Menu;
  } else if (wifiTestView == WifiTestView::AlarmEditor) {
    decrementWifiTestAlarmField();
    wifiTestViewStartedAt = millis();
    forceWifiTestRedraw = true;
    return;
  } else if (wifiTestView == WifiTestView::Menu) {
    wifiTestView = WifiTestView::Home;
  } else {
    return;
  }
  wifiTestViewStartedAt = millis();
  forceWifiTestRedraw = true;
  Serial.println(previousView == WifiTestView::Home
                     ? F("長按：開啟功能選單。")
                     : wifiTestView == WifiTestView::Menu
                           ? F("長按：返回功能選單。")
                           : F("長按：返回手錶主頁。"));
}

void handleWifiTestShortClick() {
  if (wifiTestAlarmDialog != TftDisplay::AlarmDialog::None) {
    wifiTestAlarmDialogSelection =
        (wifiTestAlarmDialogSelection + 1) % 2;
  } else if (wifiTestView == WifiTestView::Menu) {
    wifiTestMenuSelection =
        (wifiTestMenuSelection + 1) % WIFI_TEST_MENU_ITEM_COUNT;
  } else if (wifiTestView == WifiTestView::Weather) {
    const uint8_t nextPage =
        (static_cast<uint8_t>(wifiTestWeatherPage) + 1) % 3;
    wifiTestWeatherPage = static_cast<TftDisplay::WeatherPage>(nextPage);
  } else if (wifiTestView == WifiTestView::Language) {
    wifiTestLanguageSelection =
        (wifiTestLanguageSelection + 1) % TftDisplay::LANGUAGE_COUNT;
  } else if (wifiTestView == WifiTestView::LanguageConfirm) {
    wifiTestLanguageConfirmSelection =
        (wifiTestLanguageConfirmSelection + 1) % 2;
  } else if (wifiTestView == WifiTestView::Alarm) {
    if (!wifiTestAlarmRinging) {
      wifiTestAlarmSelection =
          (wifiTestAlarmSelection + 1) % WIFI_TEST_ALARM_COUNT;
      wifiTestAlarmEditInvalid = false;
    }
  } else if (wifiTestView == WifiTestView::AlarmEditor) {
    incrementWifiTestAlarmField();
  }
  wifiTestViewStartedAt = millis();
  forceWifiTestRedraw = true;
}

void handleWifiTestDoubleClick() {
  if (wifiTestAlarmDialog == TftDisplay::AlarmDialog::RingingAction) {
    closeWifiTestAlarmDialog(
        wifiTestAlarmDialogSelection == 0
            ? WifiTestAlarmDialogAction::Snooze
            : WifiTestAlarmDialogAction::Dismiss);
  } else if (wifiTestAlarmDialog == TftDisplay::AlarmDialog::DeleteConfirm) {
    closeWifiTestAlarmDialog(
        wifiTestAlarmDialogSelection == 0
            ? WifiTestAlarmDialogAction::Delete
            : WifiTestAlarmDialogAction::CancelDelete);
  } else if (wifiTestView == WifiTestView::AlarmEditor) {
    confirmWifiTestAlarmField();
  } else if (wifiTestView == WifiTestView::Menu &&
             wifiTestMenuSelection == 0) {
    wifiTestView = WifiTestView::Weather;
    wifiTestWeatherPage = TftDisplay::WeatherPage::Current;
    Serial.println(F("雙擊：開啟天氣；短按切換資訊頁，雙擊更新。"));
  } else if (wifiTestView == WifiTestView::Menu &&
             wifiTestMenuSelection == 1) {
    wifiTestLanguageSelection =
        static_cast<uint8_t>(TftDisplay::currentLanguage());
    wifiTestView = WifiTestView::Language;
  } else if (wifiTestView == WifiTestView::Menu &&
             wifiTestMenuSelection == 2) {
    wifiTestView = WifiTestView::Alarm;
  } else if (wifiTestView == WifiTestView::Alarm) {
    if (wifiTestAlarms[wifiTestAlarmSelection].configured) {
      TftDisplay::AlarmSchedule &alarm =
          wifiTestAlarms[wifiTestAlarmSelection];
      if (alarm.enabled) {
        alarm.enabled = false;
        wifiTestAlarmEditInvalid = false;
      } else if (alarmIsInFuture(alarm)) {
        alarm.enabled = true;
        wifiTestAlarmEditInvalid = false;
      } else {
        wifiTestAlarmEditInvalid = true;
        Serial.println(F("Cannot enable an alarm in the past."));
      }
      if (!wifiTestAlarmEditInvalid) {
        saveWifiTestAlarm(wifiTestAlarmSelection);
      }
    }
  } else if (wifiTestView == WifiTestView::Language) {
    wifiTestView = WifiTestView::LanguageConfirm;
    wifiTestLanguageConfirmSelection = 0;
  } else if (wifiTestView == WifiTestView::LanguageConfirm) {
    if (wifiTestLanguageConfirmSelection == 0) {
      TftDisplay::setLanguage(
          static_cast<TftDisplay::Language>(wifiTestLanguageSelection));
    }
    wifiTestView = WifiTestView::Language;
  } else if (wifiTestView == WifiTestView::Weather) {
    pendingWeatherRefresh.store(true);
    Serial.println(F("雙擊：要求立即更新天氣。"));
  } else {
    return;
  }
  wifiTestViewStartedAt = millis();
  forceWifiTestRedraw = true;
}

void handleWifiTestTripleClick() {
  if (wifiTestView == WifiTestView::AlarmEditor) {
    wifiTestAlarmEditInvalid = false;
    wifiTestView = WifiTestView::Alarm;
    wifiTestViewStartedAt = millis();
    forceWifiTestRedraw = true;
    Serial.println(F("Alarm edit canceled."));
    return;
  }
  if (wifiTestView == WifiTestView::Alarm && !wifiTestAlarmRinging &&
      wifiTestAlarmDialog == TftDisplay::AlarmDialog::None) {
    beginWifiTestAlarmEdit();
    return;
  }
  handleWifiTestDoubleClick();
}

enum class WifiTestButtonAction : uint8_t {
  None,
  ShortClick,
  DoubleClick,
  TripleClick,
  LongPress
};

QueueHandle_t wifiTestButtonQueue = nullptr;


void wifiTestButtonTask(void*) {
  bool rawState = HIGH;
  bool stableState = HIGH;
  bool longPressHandled = false;
  uint8_t clickCount = 0;
  unsigned long debounceStartedAt = 0;
  unsigned long pressedAt = 0;
  unsigned long lastPressAt = 0;
  unsigned long lastReleaseAt = 0;

  constexpr unsigned long DEBOUNCE_MS = 20;
  constexpr unsigned long LONG_PRESS_MS = 650;
  constexpr unsigned long MULTI_CLICK_GAP_MS = 450;

  for (;;) {
    const unsigned long now = millis();
    const bool currentRawState = digitalRead(CLEAR_BUTTON_PIN);

    if (currentRawState != rawState) {
      rawState = currentRawState;
      debounceStartedAt = now;
    }

    if (now - debounceStartedAt >= DEBOUNCE_MS &&
        stableState != currentRawState) {
      stableState = currentRawState;

      if (stableState == LOW) {
        if (clickCount > 0 && (now - lastPressAt > MULTI_CLICK_GAP_MS)) {
          clickCount = 0;
        }
        pressedAt = now;
        lastPressAt = now;
        longPressHandled = false;
      } else {
        if (!longPressHandled && wifiTestView != WifiTestView::Connecting) {
          ++clickCount;
          lastReleaseAt = now;

          const bool allowTripleClick =
              wifiTestView == WifiTestView::AlarmEditor ||
              (wifiTestView == WifiTestView::Alarm &&
               !wifiTestAlarmRinging &&
               wifiTestAlarmDialog == TftDisplay::AlarmDialog::None);
          if (!allowTripleClick && clickCount >= 2) {
            WifiTestButtonAction action = WifiTestButtonAction::DoubleClick;
            if (wifiTestButtonQueue != nullptr) {
              xQueueSend(wifiTestButtonQueue, &action, 0);
            }
            clickCount = 0;
          } else if (allowTripleClick && clickCount >= 3) {
            WifiTestButtonAction action = WifiTestButtonAction::TripleClick;
            if (wifiTestButtonQueue != nullptr) {
              xQueueSend(wifiTestButtonQueue, &action, 0);
            }
            clickCount = 0;
          }
        }
      }
    }

    if (stableState == LOW && !longPressHandled &&
        (now - pressedAt >= LONG_PRESS_MS)) {
      longPressHandled = true;
      clickCount = 0;
      WifiTestButtonAction action = WifiTestButtonAction::LongPress;
      if (wifiTestButtonQueue != nullptr) {
        xQueueSend(wifiTestButtonQueue, &action, 0);
      }
    }

    if (clickCount > 0 && stableState == HIGH &&
        (now - lastReleaseAt >= MULTI_CLICK_GAP_MS)) {
      WifiTestButtonAction action = (clickCount == 1)
                                        ? WifiTestButtonAction::ShortClick
                                        : WifiTestButtonAction::DoubleClick;
      if (wifiTestButtonQueue != nullptr) {
        xQueueSend(wifiTestButtonQueue, &action, 0);
      }
      clickCount = 0;
    }

    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void processWifiTestButton() {
  if (wifiTestButtonQueue == nullptr) return;
  WifiTestButtonAction action = WifiTestButtonAction::None;
  while (xQueueReceive(wifiTestButtonQueue, &action, 0) == pdTRUE) {
    switch (action) {
      case WifiTestButtonAction::ShortClick:
        handleWifiTestShortClick();
        break;
      case WifiTestButtonAction::DoubleClick:
        handleWifiTestDoubleClick();
        break;
      case WifiTestButtonAction::TripleClick:
        handleWifiTestTripleClick();
        break;
      case WifiTestButtonAction::LongPress:
        handleWifiTestLongPress();
        break;
      default:
        break;
    }
  }
}



}  // namespace

#if WIFI_TEST_MODE
void setup() {
  Serial.begin(115200);
  delay(300);
  pinMode(BUZZER_PIN, OUTPUT);

  digitalWrite(BUZZER_PIN, LOW);
  pinMode(CLEAR_BUTTON_PIN, INPUT_PULLUP);

  wifiTestButtonQueue = xQueueCreate(8, sizeof(WifiTestButtonAction));
  if (wifiTestButtonQueue != nullptr) {
      xTaskCreatePinnedToCore(wifiTestButtonTask, "BtnTask", 2048, nullptr, 1,
                          nullptr, 1);

  } else {
    Serial.println(F("[Button] Could not create button event queue."));
  }

  TftDisplay::begin(Wire, 0x3C, true);
  HttpsRequestLock::mutex = xSemaphoreCreateMutex();
  if (HttpsRequestLock::mutex == nullptr) {
    Serial.println(F("[HTTPS] Could not create request mutex."));
  }
  wifiTestLanguageSelection =
      static_cast<uint8_t>(TftDisplay::currentLanguage());
  loadWifiTestAlarms();
  const bool configured = wifiCredentialsConfigured();
  TftDisplay::drawWifiTestStatus(
      configured ? "CONNECTING..." : "CHECK CONFIG", false);

  wifiStartupStarted.store(true);
  startWifi();
  startWeatherTask();
  Serial.println(
      F("Wi-Fi/map watch test mode: GPS hardware, MPU6050, BLE and cloud are disabled."));
}


void loop() {
  static int previousStatus = -1;
  static bool wasConnected = false;
  static bool hasConnected = false;
  const wl_status_t status = WiFi.status();
  const bool connected = status == WL_CONNECTED;

  if (static_cast<int>(status) != previousStatus) {
    previousStatus = static_cast<int>(status);
    const bool configured = wifiCredentialsConfigured();
    const String statusText = !configured
                                  ? "CHECK CONFIG"
                                  : connected ? "CONNECTED"
                                              : wifiTestStatusText(status);
    if (wifiTestView == WifiTestView::Connecting) {
      TftDisplay::drawWifiTestStatus(
          statusText, connected,
          connected ? WiFi.SSID() : String(),
          connected ? WiFi.localIP().toString() : String());
    }
    Serial.printf("Wi-Fi 狀態碼：%d (%s)\n",
                  static_cast<int>(status),
                  configured ? statusText.c_str() : "請設定 secrets.h");
  }

  if (connected && !wasConnected) {
    startWifiTestBeeps();
    wifiTestBeepsPending = true;
    hasConnected = true;
    Serial.println(F("Wi-Fi 連線成功，蜂鳴器提示三聲。"));
  } else if (!connected && wasConnected) {
    stopWifiTestBeeps();
    if (wifiTestBeepsPending) {
      wifiTestBeepsPending = false;
    }
    wifiTestTimeSyncStarted = false;
    wifiTestTimeSynchronized = false;
    Serial.println(F("Wi-Fi 連線中斷。"));
  }
  wasConnected = connected;

  updateWifiTestBeeps();

  if (wifiTestBeepsPending && wifiTestBeepsRemaining == 0 &&
      !wifiTestBuzzerOn) {
    wifiTestBeepsPending = false;
    if (!wifiTestHomeReady) {
      wifiTestHomeReady = true;
      wifiTestView = WifiTestView::Home;
      wifiTestViewStartedAt = millis();
      Serial.println(F("三聲提示完成，進入手錶主頁。"));
    }
  }

    processWifiTestButton();

  static unsigned long wifiTestTimeSyncStartedAt = 0;
  if (wifiTestHomeReady && connected) {
    if (!wifiTestTimeSyncStarted) {
      configTzTime("CST-8", "pool.ntp.org", "time.nist.gov",
                   "https://cloudflare.com");
      wifiTestTimeSyncStarted = true;
      wifiTestTimeSyncStartedAt = millis();
      Serial.println(F("手錶測試：正在同步台灣網路時間 (UTC+8)。"));
    }
    if (!wifiTestTimeSynchronized) {
      struct tm timeInfo;
      if (getLocalTime(&timeInfo, 0) ||
          (millis() - wifiTestTimeSyncStartedAt >= 3000 &&
           syncHttpFallbackTime())) {
        wifiTestTimeSynchronized = true;
        wifiTestTimeHasEverSynchronized = true;
        Serial.println(F("手錶測試：台灣網路時間同步完成。"));
      }
    }
  }

  migrateLegacyAlarmIfNeeded();
  updateWifiTestAlarm();

  if (wifiTestView != WifiTestView::Connecting) {
    static WifiTestView lastRenderedView = WifiTestView::Connecting;
    static uint8_t lastRenderedMenu = 255;
    static uint8_t lastRenderedLanguage = 255;
    static uint8_t lastRenderedLanguageConfirm = 255;
    static TftDisplay::WeatherPage lastRenderedWeatherPage =
        static_cast<TftDisplay::WeatherPage>(255);
    static bool lastRenderedAlarmRinging = false;
    static TftDisplay::AlarmDialog lastRenderedAlarmDialog =
        TftDisplay::AlarmDialog::None;
    static uint8_t lastRenderedAlarmDialogSelection = 255;
    static bool lastRenderedAlarmDialogClosing = false;
    static bool lastRenderedAlarmEditInvalid = false;
    static uint8_t lastRenderedAlarmSelection = 255;
    static uint8_t lastRenderedAlarmEditField = 255;
    static unsigned long lastRenderedAt = 0;
    static unsigned long alarmAnimationUntil = 0;

        const bool viewChanged = forceWifiTestRedraw ||
                             (wifiTestView != lastRenderedView) ||
                             (wifiTestMenuSelection != lastRenderedMenu) ||
                             (wifiTestLanguageSelection !=
                              lastRenderedLanguage) ||
                             (wifiTestLanguageConfirmSelection !=
                              lastRenderedLanguageConfirm) ||
                             (wifiTestWeatherPage != lastRenderedWeatherPage) ||
                             (wifiTestAlarmRinging !=
                              lastRenderedAlarmRinging) ||
                             (wifiTestAlarmDialog !=
                              lastRenderedAlarmDialog) ||
                             (wifiTestAlarmDialogSelection !=
                              lastRenderedAlarmDialogSelection) ||
                             (wifiTestAlarmDialogClosing !=
                              lastRenderedAlarmDialogClosing) ||
                             (wifiTestAlarmSelection !=
                              lastRenderedAlarmSelection) ||
                             (wifiTestAlarmEditField !=
                              lastRenderedAlarmEditField) ||
                             (wifiTestAlarmEditInvalid !=
                              lastRenderedAlarmEditInvalid);
    const unsigned long now = millis();
    const bool animatedWeather =
        wifiTestView == WifiTestView::Weather &&
        wifiTestWeatherPage == TftDisplay::WeatherPage::Current;
    const bool animatedAlarm = wifiTestView == WifiTestView::Alarm ||
                               wifiTestView == WifiTestView::AlarmEditor;
    if (viewChanged && animatedAlarm) {
      alarmAnimationUntil = now + TftDisplay::DISPLAY_TRANSITION_MS;
    }
    const bool alarmDialogAnimating =
        wifiTestAlarmDialog != TftDisplay::AlarmDialog::None &&
        !wifiTestAlarmDialogClosing &&
        now - wifiTestAlarmDialogStartedAt < 220;
    const bool alarmAnimationActive =
        animatedAlarm && !wifiTestAlarmDialogClosing &&
        (wifiTestView == WifiTestView::AlarmEditor ||
         alarmDialogAnimating ||
         static_cast<long>(alarmAnimationUntil - now) > 0);
    const bool genericTransitionActive =
        !animatedAlarm && !animatedWeather &&
        now - wifiTestViewStartedAt <
            TftDisplay::DISPLAY_TRANSITION_MS +
                TftDisplay::DISPLAY_FRAME_INTERVAL_MS;
    const unsigned long frameInterval =
        animatedWeather || alarmAnimationActive || genericTransitionActive
            ? TftDisplay::DISPLAY_FRAME_INTERVAL_MS
            : 300;
    const bool periodicRedraw =
        !animatedAlarm || alarmAnimationActive;
    if (viewChanged ||
        (periodicRedraw && now - lastRenderedAt >= frameInterval)) {
      forceWifiTestRedraw = false;
      lastRenderedView = wifiTestView;
      lastRenderedMenu = wifiTestMenuSelection;
      lastRenderedLanguage = wifiTestLanguageSelection;
      lastRenderedLanguageConfirm = wifiTestLanguageConfirmSelection;
      lastRenderedWeatherPage = wifiTestWeatherPage;
      lastRenderedAlarmRinging = wifiTestAlarmRinging;
      lastRenderedAlarmDialog = wifiTestAlarmDialog;
      lastRenderedAlarmDialogSelection = wifiTestAlarmDialogSelection;
      lastRenderedAlarmDialogClosing = wifiTestAlarmDialogClosing;
      lastRenderedAlarmSelection = wifiTestAlarmSelection;
      lastRenderedAlarmEditField = wifiTestAlarmEditField;
      lastRenderedAlarmEditInvalid = wifiTestAlarmEditInvalid;
      lastRenderedAt = now;

      TftDisplay::FrameState state;
      state.wifiConnected = connected;
      state.wifiConfigured = wifiCredentialsConfigured();
      state.wifiConnectionLost = hasConnected && !connected;
      state.rssi = connected ? WiFi.RSSI() : 0;
      state.timeSynchronized = wifiTestTimeSynchronized;
      state.alarmTimeAvailable = wifiTestTimeHasEverSynchronized;
      const GpsReading location = getGpsReading();
      state.gpsFix = location.valid && currentGpsFix();
      state.gpsAgeMs = gps.location.age();
      state.alarmRinging = wifiTestAlarmRinging;
      state.alarmEditInvalid = wifiTestAlarmEditInvalid;
      state.alarmDialog = wifiTestAlarmDialog;
      state.alarmDialogSelection = wifiTestAlarmDialogSelection;
      state.alarmDialogClosing = wifiTestAlarmDialogClosing;
      const unsigned long dialogElapsed =
          now - wifiTestAlarmDialogStartedAt;
      state.alarmDialogElapsedMs = static_cast<uint16_t>(
          dialogElapsed > 220 ? 220 : dialogElapsed);
      state.latitude = location.latitude;
      state.longitude = location.longitude;
      state.menuSelection = wifiTestMenuSelection;
      state.alarmSelection = wifiTestAlarmSelection;
      state.alarmEditField = wifiTestAlarmEditField;
      state.alarmDraft = wifiTestAlarmDraft;
      for (uint8_t index = 0; index < WIFI_TEST_ALARM_COUNT; ++index) {
        state.alarms[index] = wifiTestAlarms[index];
      }
      state.languageSelection = wifiTestLanguageSelection;
      state.languageConfirmSelection = wifiTestLanguageConfirmSelection;
      state.weatherPage = wifiTestWeatherPage;
      state.weather = getWeatherReading();
      state.weatherFetchFailed = weatherFetchFailed.load();
      state.weatherErrorCode = weatherLastErrorCode.load();
      state.weatherFailureStage = weatherFailureStage.load();
      TftDisplay::DisplayScene scene = TftDisplay::DisplayScene::Home;
      if (wifiTestView == WifiTestView::Menu) {
        scene = TftDisplay::DisplayScene::FunctionMenu;
      } else if (wifiTestView == WifiTestView::Language) {
        scene = TftDisplay::DisplayScene::LanguageMenu;
      } else if (wifiTestView == WifiTestView::LanguageConfirm) {
        scene = TftDisplay::DisplayScene::LanguageConfirm;
      } else if (wifiTestView == WifiTestView::Weather) {
        scene = TftDisplay::DisplayScene::Weather;
      } else if (wifiTestView == WifiTestView::Alarm) {
        scene = TftDisplay::DisplayScene::AlarmClock;
      } else if (wifiTestView == WifiTestView::AlarmEditor) {
        scene = TftDisplay::DisplayScene::AlarmEditor;
      }
      TftDisplay::draw(scene, wifiTestViewStartedAt, wifiTestViewStartedAt,
                       state, viewChanged);
    }
  }

  delay(1);
}

#else
void setup() {
WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);  // 防止 Wi-Fi 啟動瞬間電流脈衝造成低電壓誤重啟
pinMode(BUZZER_PIN, OUTPUT);
digitalWrite(BUZZER_PIN, LOW);
pinMode(LED_A_PIN, OUTPUT);
pinMode(LED_B_PIN, OUTPUT);
digitalWrite(LED_A_PIN, LOW);
digitalWrite(LED_B_PIN, LOW);
Serial.begin(115200);
delay(300);
lastResetReason = esp_reset_reason();
Serial.printf("ESP32 reset reason: %s (%d)\n",
              resetReasonDescription(lastResetReason),
              static_cast<int>(lastResetReason));
reportMemorySnapshot("after boot");
pinMode(LED_A_PIN, OUTPUT);
pinMode(LED_B_PIN, OUTPUT);
pinMode(BUZZER_PIN, OUTPUT);
pinMode(CLEAR_BUTTON_PIN, INPUT_PULLUP);
digitalWrite(LED_A_PIN, LOW);
digitalWrite(LED_B_PIN, LOW);
digitalWrite(BUZZER_PIN, LOW);
lastRawButtonState = digitalRead(CLEAR_BUTTON_PIN);
stableButtonState = lastRawButtonState;
Wire1.begin(MPU_SDA_PIN, MPU_SCL_PIN);
oledReady = TftDisplay::begin(Wire, 0x3C);
if (!oledReady) {
Serial.println(F("OLED 初始化失敗，請檢查 I2C 接線或位址 (0x3C/0x3D)。"));
}
HttpsRequestLock::mutex = xSemaphoreCreateMutex();
if (HttpsRequestLock::mutex == nullptr) {
  Serial.println(F("[HTTPS] Could not create request mutex."));
}
mpuReady.store(mpu.begin(MPU6050_I2CADDR_DEFAULT, &Wire1));
if (mpuReady.load()) {
configureMpu();
Serial.println(F("MPU6050 初始化成功。"));
} else {
Serial.println(F("MPU6050 初始化失敗，請檢查 I2C 接線。"));
}
Serial2.begin(9600, SERIAL_8N1, 16, 17);
Serial.println(F("GPS 序列埠已啟動。"));
// secureClient.setCACert(AIO_ROOT_CA);
mqttClient.setServer(AIO_HOST, AIO_PORT);
mqttClient.setKeepAlive(45);
mqttClient.setCallback(onMqttMessage);
esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);
BLEDevice::init(BLE_DEVICE_NAME);
esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, ESP_PWR_LVL_N0);
BLEDevice::setMTU(64);
const BaseType_t taskCreated = xTaskCreatePinnedToCore(
    mpuSensorTask, "Sensor", 2560, nullptr, 3, &sensorTaskHandle, 1);
sensorTaskStarted = taskCreated == pdPASS;
if (sensorTaskStarted) {
  Serial.println(F("MPU6050 感測背景工作已啟動，取樣週期 20 ms。"));
} else {
  Serial.println(F("感測與 BLE 狀態背景工作建立失敗，改由主迴圈處理。"));
}
wifiTestButtonQueue = xQueueCreate(8, sizeof(WifiTestButtonAction));
if (wifiTestButtonQueue != nullptr) {
  xTaskCreatePinnedToCore(wifiTestButtonTask, "BtnTask", 2560, nullptr, 2,
                          nullptr, 1);
}
wifiTestLanguageSelection = static_cast<uint8_t>(TftDisplay::currentLanguage());
loadWifiTestAlarms();
startBleServer();

gpsUiActive = true;
oledScene = OledScene::Startup;
oledSceneStartedAt = millis();
beginBuzzerSignal(BuzzerSignal::Boot);
showOledSceneImmediately();
}
void reportSystemSnapshot() {
static unsigned long lastReport = 0;
const unsigned long now = millis();
if (now - lastReport < 1000) return;
lastReport = now;
String message = "系統狀態 | 運行秒數:" + String(now / 1000);
const wl_status_t wifiStatus = WiFi.status();
if (!wifiStartupStarted.load()) {
  message += " | Wi-Fi:尚未啟動";
} else if (wifiStatus == WL_CONNECTED) {
  message += " | Wi-Fi:已連線 IP:" + WiFi.localIP().toString() +
      " RSSI:" + String(WiFi.RSSI()) + "dBm";
} else {
  message += " | Wi-Fi:未連線 狀態碼:" +
      String(static_cast<int>(wifiStatus)) + " (" +
      String(wifiStatusDescription(wifiStatus)) + ")";
}

const GpsReading location = getGpsReading();
if (location.valid && currentGpsFix()) {
  message += " | GPS:已定位 " + String(location.latitude, 6) + "," +
      String(location.longitude, 6) + " age:" +
      String(gps.location.age()) + "ms";
} else {
  message += " | GPS:搜尋中 收到字元:" + String(gps.charsProcessed());
}

if (mpuReady.load()) {
  const MpuReading reading = getMpuReading();
  message += " | MPU6050:已啟動 加速度(g) X:" +
      String(reading.accelerationXG, 3) + " Y:" +
      String(reading.accelerationYG, 3) + " Z:" +
      String(reading.accelerationZG, 3) + " 角速度(dps) X:" +
      String(reading.rotationXDegreesPerSecond, 1) + " Y:" +
      String(reading.rotationYDegreesPerSecond, 1) + " Z:" +
      String(reading.rotationZDegreesPerSecond, 1) + " 溫度:" +
      String(reading.temperatureCelsius, 1) + "C";
} else {
  message += " | MPU6050:初始化失敗";
}
message += String(" | BLE:") +
    (!bleStarted ? "尚未啟動" :
     bleClientConnected.load() ? "已連線" : "等待連線");
message += String(" | 跌倒警報:") +
    (alarmTriggered.load() ? "觸發" : "正常");
message += String(" | 網路校時:") +
    (timeWasSynchronized ? "已同步" : "未同步");
message += String(" | Adafruit IO:") +
    (!aioCredentialsConfigured() ? "未設定" :
     mqttClient.connected() ? "已連線" : "未連線");
logMessage(message);
static OsmMap::Status lastReportedMapStatus =
    static_cast<OsmMap::Status>(255);
static int lastReportedMapError = -1;
const OsmMap::Status mapStatus = OsmMap::status();
const int mapError = OsmMap::lastError();
if (mapStatus != lastReportedMapStatus || mapError != lastReportedMapError) {
  lastReportedMapStatus = mapStatus;
  lastReportedMapError = mapError;
  logOsmMapStatus();
}
static unsigned long lastHeapReport = 0;
if (now - lastHeapReport >= 10000) {
  lastHeapReport = now;
  char heapMessage[112];
  snprintf(heapMessage, sizeof(heapMessage),
           "記憶體 | free:%u B | max block:%u B | min:%u B",
           static_cast<unsigned>(ESP.getFreeHeap()),
           static_cast<unsigned>(
               heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)),
           static_cast<unsigned>(ESP.getMinFreeHeap()));
  logMessage(heapMessage);
}
}
void loop() {
  static bool prevBleConnected = false;
  serviceWeatherBlePause();
  processMotionCaptureSerial();
  const MotionDataLabel startedCaptureLabel =
      static_cast<MotionDataLabel>(
          pendingMotionCaptureStartedLabel.exchange(0));
  if (startedCaptureLabel != MotionDataLabel::None) {
    char startedMessage[64];
    snprintf(startedMessage, sizeof(startedMessage),
             "CAPTURE_STARTED,%s,%u",
             motionDataLabelName(startedCaptureLabel),
             static_cast<unsigned>(MOTION_BLE_CAPTURE_DURATION_MS / 1000));
    logMessage(String(startedMessage));
  }
  if (pendingMotionCaptureBusy.exchange(false)) {
    logMessage(F("CAPTURE_BUSY"));
  }
  if (pendingMotionCaptureStopped.exchange(false)) {
    logMessage(F("CAPTURE_STOPPED"));
  }
  const MotionDataLabel completedCaptureLabel =
      static_cast<MotionDataLabel>(
          pendingMotionCaptureCompletedLabel.exchange(0));
  if (completedCaptureLabel != MotionDataLabel::None) {
    beginBuzzerSignal(BuzzerSignal::DataCaptureComplete);
    String completedMessage = "CAPTURE_DONE,";
    completedMessage += motionDataLabelName(completedCaptureLabel);
    logMessage(completedMessage);
  }
  const bool nowBleConnected = bleClientConnected.load();
  if (nowBleConnected && !prevBleConnected) {
    sendBleStatusSnapshot();
  }
  prevBleConnected = nowBleConnected;
  processBleLogQueue();
if (pendingBleConnectBeep.exchange(false) && !alarmTriggered.load()) {
  beginBuzzerSignal(BuzzerSignal::GpsAcquired);
}
if (!sensorTaskStarted) readFallSensor();
if (pendingSensorFallNotice.exchange(false)) {
  const MpuReading reading = getMpuReading();
  const float totalG = sqrtf(reading.accelerationXG * reading.accelerationXG +
                             reading.accelerationYG * reading.accelerationYG +
                             reading.accelerationZG * reading.accelerationZG);
  logMessage(String("警報已觸發：MPU6050 合成加速度超過 ") +
             String(FALL_IMPACT_G, 1) + " g");
  logMessage("合成加速度：" + String(totalG, 2) + " g");
}
processAlarmControls();
updateAlarmOutputs();
readGpsReceiver();
reportSystemSnapshot();
updateGpsUi();
if (gpsStartupHomePending) {
  gpsStartupHomePending = false;
  wifiTestHomeReady = true;
  wifiTestView = WifiTestView::Home;
  wifiTestViewStartedAt = millis();
  setOledScene(OledScene::Home);
  wifiStartupRequestedAt = millis();
  wifiStartupPending = true;
}

if (bleStarted && !bleAdvertisingStarted) {
startBleAdvertising();
}
if (wifiStartupPending &&
    millis() - wifiStartupRequestedAt >= WIFI_STARTUP_HOME_DELAY_MS) {
  wifiStartupPending = false;
  wifiStartupStarted.store(true);
  startWifi();
}

static unsigned long timeSyncedAt = 0;
const bool mapIsDownloading = (OsmMap::status() == OsmMap::Status::Loading);

if (bleStarted && millis() - lastBleUpdate >= BLE_UPDATE_INTERVAL_MS) {
  lastBleUpdate = millis();
  updateBleData();
}
if (wifiStartupStarted.load()) {
  reportWifiStatus();
  if (WiFi.status() == WL_CONNECTED && !mapIsDownloading) {
    if (timeWasSynchronized || !timeSyncFailed ||
        millis() - lastTimeSyncFailure >= 5000) {
      if (synchronizeClock()) {
        if (timeSyncedAt == 0) {
          timeSyncedAt = millis();
          wifiTestTimeSynchronized = true;
          wifiTestTimeHasEverSynchronized = true;
        }
        // Keep the home screen available if GPS time was unavailable at startup.
        if (!wifiTestHomeReady) {
          wifiTestHomeReady = true;
          wifiTestView = WifiTestView::Home;
          wifiTestViewStartedAt = millis();
          setOledScene(OledScene::Home);
        }
                // 進手錶主頁 2 秒後，背景穩定上傳 Adafruit IO 網站雲端資料
        // 進手錶主頁 2 秒後，背景穩定上傳 Adafruit IO 網站雲端資料
if (millis() - timeSyncedAt >= 2000) {
  publishDeviceData();
}
        //等 GPS 與開機動畫全部跑完、穩定進入主頁且校時完成後 5 秒，再安全啟動藍牙
        //if (!bleStarted && millis() - timeSyncedAt >= 8000) {
        //startBleServer();
        

      }
    }
  }
}


if (wifiTestHomeReady) {
  migrateLegacyAlarmIfNeeded();
  updateWifiTestAlarm();
  if (!alarmTriggered.load()) {
    processWifiTestButton();
  }

  const bool weatherPageActive = wifiTestView == WifiTestView::Weather;
  const bool wasWeatherPageActive = allowWeatherFetch.exchange(weatherPageActive);
  if (weatherPageActive && !wasWeatherPageActive) {
    weatherFetchFailed.store(false);
    weatherLastErrorCode.store(0);
    weatherFailureStage.store(TftDisplay::WeatherFailureStage::None);
  }
  if (allowWeatherFetch.load() && !weatherTaskStarted) {
    startWeatherTask();
  }

  OledScene targetScene = OledScene::Home;
  if (wifiTestView == WifiTestView::Menu) targetScene = OledScene::FunctionMenu;
  else if (wifiTestView == WifiTestView::Language) targetScene = OledScene::LanguageMenu;
  else if (wifiTestView == WifiTestView::LanguageConfirm) targetScene = OledScene::LanguageConfirm;
  else if (wifiTestView == WifiTestView::Weather) targetScene = OledScene::Weather;
  else if (wifiTestView == WifiTestView::Alarm) targetScene = OledScene::AlarmClock;
  else if (wifiTestView == WifiTestView::AlarmEditor) targetScene = OledScene::AlarmEditor;

  const bool sceneChanged = (oledScene != targetScene) || forceWifiTestRedraw;
  if (oledScene != targetScene) {
    oledScene = targetScene;
    oledSceneStartedAt = wifiTestViewStartedAt;
  }

  static unsigned long lastHomeDrawMs = 0;
  const unsigned long now = millis();
  // 只有在剛切換畫面/選項的 450ms 動畫期間用 40ms (25FPS) 播動畫，平時維持 250ms 不佔 CPU
  const bool inTransition = (now - wifiTestViewStartedAt < 450);
  const unsigned long drawInterval = inTransition ? 40 : 250;
  if (sceneChanged || alarmTriggered.load() || (now - lastHomeDrawMs >= drawInterval)) {
    lastHomeDrawMs = now;
    TftDisplay::FrameState state = currentOledFrameState();
    state.alarmTimeAvailable = wifiTestTimeHasEverSynchronized;
    state.alarmRinging = wifiTestAlarmRinging;
    state.alarmEditInvalid = wifiTestAlarmEditInvalid;
    state.alarmDialog = wifiTestAlarmDialog;
    state.alarmDialogSelection = wifiTestAlarmDialogSelection;
    state.alarmDialogClosing = wifiTestAlarmDialogClosing;
    const unsigned long dialogElapsed = now - wifiTestAlarmDialogStartedAt;
    state.alarmDialogElapsedMs = static_cast<uint16_t>(dialogElapsed > 220 ? 220 : dialogElapsed);
    state.menuSelection = wifiTestMenuSelection;
    state.alarmSelection = wifiTestAlarmSelection;
    state.alarmEditField = wifiTestAlarmEditField;
    state.alarmDraft = wifiTestAlarmDraft;
    for (uint8_t index = 0; index < WIFI_TEST_ALARM_COUNT; ++index) {
      state.alarms[index] = wifiTestAlarms[index];
    }
    state.languageSelection = wifiTestLanguageSelection;
    state.languageConfirmSelection = wifiTestLanguageConfirmSelection;
    state.weatherPage = wifiTestWeatherPage;

    TftDisplay::draw(oledScene, oledSceneStartedAt, gpsSearchStartedAt, state, forceWifiTestRedraw);
    forceWifiTestRedraw = false;
  }
} else {
  drawOledScene();
}
delay(1);
}
#endif

