#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "osm_map.h"
#include "ui_localization.h"

namespace TftDisplay {

enum class DisplayScene : uint8_t {
  Startup,
  GpsSearching,
  GpsFixProgress,
  Home,
  FunctionMenu,
  AlarmClock,
  AlarmEditor,
  MapTypeMenu,
  LanguageMenu,
  LanguageConfirm,
  Weather,
  MapLoading,
  MapDisplay,
  MapUnavailable,
  WifiNotConfigured,
  WifiConnecting,
  WifiOnline,
  WifiOffline,
  TimeSyncing,
  TimeSyncFailed,
  CloudNotConfigured,
  CloudConnecting,
  CloudOnline,
  CloudError,
  CloudUploading,
  CommandReceived
};

enum class WeatherPage : uint8_t {
  Current,
  Hourly,
  Daily
};

enum class WeatherFailureStage : uint8_t {
  None,
  Url,
  Lock,
  Memory,
  Tls,
  Write,
  Buffer,
  Read,
  Json,
  Mqtt
};

enum class AlarmDialog : uint8_t {
  None,
  RingingAction,
  DeleteConfirm
};

constexpr uint8_t WEATHER_HOURLY_COUNT = 6;
constexpr uint8_t WEATHER_DAILY_COUNT = 7;
constexpr uint8_t ALARM_COUNT = 6;

struct HourlyForecast {
  float temperatureC = 0.0f;
  float precipitationProbability = 0.0f;
  int weatherCode = -1;
};

struct DailyForecast {
  uint8_t weekday = 0;
  float maximumTemperatureC = 0.0f;
  float minimumTemperatureC = 0.0f;
  float precipitationProbability = 0.0f;
  int weatherCode = -1;
};

struct WeatherData {
  bool available = false;
  float temperatureC = 0.0f;
  float apparentTemperatureC = 0.0f;
  float humidityPercent = 0.0f;
  float precipitationMm = 0.0f;
  float pressureHpa = 0.0f;
  float windSpeedKmh = 0.0f;
  float windDirectionDegrees = 0.0f;
  float windGustKmh = 0.0f;
  float uvIndex = 0.0f;
  int weatherCode = -1;
  char sunrise[6] = "--:--";
  char sunset[6] = "--:--";
  HourlyForecast hourly[WEATHER_HOURLY_COUNT];
  DailyForecast daily[WEATHER_DAILY_COUNT];
  uint32_t revision = 0;
};

struct AlarmSchedule {
  bool configured = false;
  bool enabled = false;
  uint16_t year = 2026;
  uint8_t month = 1;
  uint8_t day = 1;
  uint8_t hour = 7;
  uint8_t minute = 0;
  uint8_t second = 0;
};

struct FrameState {
  bool alarmTriggered = false;
  bool wifiConnected = false;
  bool wifiConfigured = false;
  bool wifiConnectionLost = false;
  int32_t rssi = 0;
  bool timeSynchronized = false;
  bool alarmTimeAvailable = false;
  bool alarmRinging = false;
  bool alarmEditInvalid = false;
  bool alarmDialogClosing = false;
  bool gpsFix = false;
  bool weatherFetchFailed = false;
  int weatherErrorCode = 0;
  WeatherFailureStage weatherFailureStage = WeatherFailureStage::None;
  uint32_t gpsAgeMs = 0;
  double latitude = 0.0;
  double longitude = 0.0;
  uint8_t menuSelection = 0;
  uint8_t alarmSelection = 0;
  uint8_t alarmEditField = 0;
  uint8_t alarmDialogSelection = 0;
  AlarmDialog alarmDialog = AlarmDialog::None;
  uint16_t alarmDialogElapsedMs = 0;
  uint8_t languageSelection = 0;
  uint8_t languageConfirmSelection = 0;
  WeatherPage weatherPage = WeatherPage::Current;
  WeatherData weather;
  AlarmSchedule alarms[ALARM_COUNT];
  AlarmSchedule alarmDraft;
  OsmMap::MapType mapType = OsmMap::MapType::Automatic;
  uint8_t mapTypeSelection = 0;
  uint8_t mapMagnification = 1;
  String commandText;
};

constexpr unsigned long DISPLAY_FRAME_INTERVAL_MS = 33;
constexpr unsigned long DISPLAY_TRANSIENT_SCENE_MS = 1800;
constexpr unsigned long DISPLAY_TRANSITION_MS = 420;
constexpr unsigned long GPS_FIX_PROGRESS_MS = 3000;
constexpr unsigned long SPLASH_WALK_IN_MS = 1400;
constexpr unsigned long SPLASH_WALK_IN_PLACE_MS = 4000;
constexpr unsigned long SPLASH_WALK_OUT_MS = 1200;

bool begin(TwoWire &wire = Wire, uint8_t i2cAddr = 0x3C,
           bool initializeMap = true);
Language currentLanguage();
void setLanguage(Language language);
void drawWifiTestStatus(const String &status, bool connected,
                        const String &ssid = "", const String &ipAddress = "");
void draw(DisplayScene scene,
          unsigned long sceneStartedAt,
          unsigned long gpsSearchStartedAt,
          const FrameState &state,
          bool force = false);

} // namespace TftDisplay
