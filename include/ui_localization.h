#pragma once

#include <Arduino.h>

namespace TftDisplay {

enum class Language : uint8_t {
  English,
  Japanese,
  Korean,
  TraditionalChinese,
  SimplifiedChinese,
  Count
};

enum class TextId : uint8_t {
  SplashName,
  SplashSystem,
  Initializing,
  PleaseFixGps,
  WifiNotConfigured,
  CheckWifiSettings,
  WifiDisconnected,
  Reconnecting,
  ConnectingWifi,
  MapWaitsWifi,
  WifiConnected,
  PreparingMap,
  GpsDisconnected,
  GpsSearching,
  Time,
  Seconds,
  Minutes,
  MoveOutdoors,
  GpsLocked,
  PreparingWifi,
  WatchHome,
  FunctionMenu,
  Map,
  Weather,
  Language,
  LanguageEnglish,
  LanguageJapanese,
  LanguageKorean,
  LanguageTraditionalChinese,
  LanguageSimplifiedChinese,
  MapType,
  OpenStreetMap,
  TaiwanMap,
  WeatherNow,
  Next6Hours,
  SevenDayForecast,
  WaitGps,
  WaitWifi,
  LoadingWeather,
  WeatherError,
  CondSun,
  CondMainlyClear,
  CondPartlyCloudy,
  CondCloudy,
  CondFog,
  CondRain,
  CondSnow,
  CondStorm,
  CondUnknown,
  Feel,
  Wind,
  Uv,
  Humidity,
  Rain,
  Pressure,
  Sunrise,
  Sunset,
  UvLow,
  UvModerate,
  UvHigh,
  UvVeryHigh,
  UvExtreme,
  MapSyncTime,
  MapBeforeTime,
  DownloadMap,
  MapErrorFormat,
  RetryMap,
  MapInitErrorFormat,
  CheckSerial,
  MapDisabled,
  GpsNoFix,
  Fall,
  Alarm,
  HelpNeeded,
  WifiTest,
  CheckConfig,
  Connecting,
  Connected,
  Ssid,
  IpAddress,
  SsidNotFound,
  ConnectFailed,
  ConnectionLost,
  Disconnected,
  ConfirmSwitch,
  Yes,
  No,
  Today,
  Sunday,
  Monday,
  Tuesday,
  Wednesday,
  Thursday,
  Friday,
  Saturday,
  Cancel,
  AlarmClock,
  AlarmEnabled,
  AlarmDisabled,
  AlarmHint,
  AlarmRinging,
  AlarmAdd,
  AlarmEditorDate,
  AlarmEditorTime,
  AlarmEditorHint,
  AlarmNeedSync,
  AlarmMustFuture,
  AlarmEditorSaveHint,
  AlarmFieldYear,
  AlarmFieldMonth,
  AlarmFieldDay,
  AlarmFieldHour,
  AlarmFieldMinute,
  AlarmFieldSecond,
  AlarmDismiss,
  AlarmSnooze,
  AlarmDelete,
  AlarmDeleteConfirm,
  AlarmConfirmHint,
  AlarmDeleteHint,
  AlarmCancelHint,
  Count
};

constexpr uint8_t LANGUAGE_COUNT =
    static_cast<uint8_t>(Language::Count);

static const char *const UI_TEXT[][static_cast<uint8_t>(TextId::Count)] = {
    {
        "SMART FALL", "GUARD SYSTEM", "Initializing...", "PLEASE FIX GPS...",
        "WiFi Not Configured", "Check WiFi settings", "WiFi Disconnected",
        "Reconnecting...", "Connecting WiFi...", "Map waits for WiFi",
        "WiFi Connected", "Preparing Map...", "GPS DISCONNECTED",
        "GPS Searching...", "Time", "sec", "min", "Move outdoors for fix",
        "GPS LOCKED!", "Preparing WiFi...", "SMART WATCH", "FUNCTION MENU",
        "MAP", "WEATHER", "LANGUAGE", "English", "Japanese", "Korean",
        "Traditional Chinese", "Simplified Chinese", "MAP TYPE", "OpenStreetMap",
        "Taiwan Rudy", "WEATHER NOW", "NEXT 6 HOURS", "7-DAY FORECAST",
        "WAITING FOR GPS", "WAITING FOR WIFI", "LOADING WEATHER",
        "WEATHER ERROR", "SUN",
        "MAINLY CLEAR", "PARTLY CLOUDY", "CLOUDY", "FOG", "RAIN", "SNOW",
        "STORM", "UNKNOWN", "FEEL", "W", "UV", "H", "R", "P", "RISE",
        "SET",         "LOW", "MOD", "HIGH", "V.HI", "EXT", "Syncing Network",
        "Time before map", "Downloading Map...", "Map Error (%d)",
        "Retry in 30s", "Map Init Error (%d)", "Check Serial Log",
        "Map test disabled", "GPS: No Fix", "FALL!", "ALARM!", "HELP NEEDED!",
        "WIFI TEST", "CHECK CONFIG", "CONNECTING...", "CONNECTED", "SSID",
        "IP", "SSID NOT FOUND", "CONNECT FAILED", "CONNECTION LOST",
        "DISCONNECTED", "Switch language?", "YES", "NO", "TOD", "SUN", "MON",
        "TUE", "WED", "THU", "FRI", "SAT", "CANCEL", "ALARM CLOCK",
        "ON", "OFF", "1:NEXT 2:ON 3:EDIT", "RING!", "+ ADD ALARM",
        "SET DATE", "SET TIME", "1:+1 HOLD:-1 2:NEXT", "SYNC CLOCK FIRST",
        "SET A FUTURE DATE", "1:+1 HOLD:-1 2:SAVE", "YEAR", "MONTH", "DAY",
        "HOUR", "MIN", "SEC", "DISMISS", "SNOOZE 5 MIN", "DELETE",
        "DELETE ALARM?", "1:CHOOSE 2:CONFIRM", "HOLD: DELETE",
        "3 CLICKS: CANCEL"
    },
    {
        "転倒検知", "安全システム", "起動中...", "GPSを確認してください",
        "WiFi未設定", "WiFi設定を確認", "WiFi切断", "再接続中...",
        "WiFi接続中...", "WiFi待機中", "WiFi接続済み", "地図準備中...",
        "GPS切断",         "GPS検索中...", "時間", "秒", "分", "屋外で測位", "GPS測位完了",
        "WiFi準備中...", "スマートウォッチ", "機能メニュー", "地図", "天気",
        "言語", "英語", "日本語", "韓国語", "繁体字中国語", "簡体字中国語",
        "地図の種類", "OpenStreetMap", "台湾地図", "現在の天気",
        "次の6時間", "7日間予報", "GPS待機中", "WiFi待機中", "天気取得中",
        "天気取得失敗",
        "晴れ", "おおむね晴れ", "晴れ時々曇り", "曇り", "霧", "雨", "雪",
        "雷雨", "不明", "体感", "風", "UV", "湿度", "雨", "気圧", "日出",
        "日没", "低", "中", "高", "非常に高い", "極端", "時刻を同期中",
        "地図前に時刻同期", "地図を取得中...", "地図エラー (%d)",
        "30秒後に再試行", "地図初期化エラー (%d)", "ログを確認",
        "地図機能停止中", "GPSなし", "転倒!", "警報!", "救助が必要!",
        "WiFiテスト", "設定を確認", "接続中...", "接続済み", "SSID", "IP",
        "SSIDなし", "接続失敗", "接続切断", "切断", "言語を変更しますか?",
        "はい", "いいえ", "今日", "日", "月", "火", "水", "木", "金", "土",
        "戻る", "アラーム", "ON", "OFF", "1:NEXT 2:ON 3:編集", "鳴!",
        "+ アラーム追加", "日付設定", "時刻設定", "短+1 HOLD:-1 2:次",
        "先に時刻同期", "未来の日付を設定", "短+1 HOLD:-1 2:SAVE", "年", "月", "日",
        "時", "分", "秒", "停止", "5分後に再鳴", "DELETE", "DELETE ALARM?",
        "1:選 2:確認", "HOLD: DEL", "3回押:戻る"
    },
    {
        "낙상 감지", "안전 시스템", "초기화 중...", "GPS를 확인하세요",
        "WiFi 미설정", "WiFi 설정 확인", "WiFi 연결 끊김", "재연결 중...",
        "WiFi 연결 중...", "지도 대기 중", "WiFi 연결됨", "지도 준비 중...",
        "GPS 연결 끊김",         "GPS 검색 중...", "시간", "초", "분", "야외에서 측위",
        "GPS 고정 완료", "WiFi 준비 중...", "스마트 워치", "기능 메뉴", "지도",
        "날씨", "언어", "영어", "일본어", "한국어", "번체 중국어", "간체 중국어",
        "지도 유형", "OpenStreetMap", "대만 지도", "현재 날씨",
        "다음 6시간", "7일 예보", "GPS 대기 중", "WiFi 대기 중",
        "날씨 불러오는 중", "날씨 요청 실패",
        "맑음", "대체로 맑음", "구름 조금", "흐림", "안개", "비", "눈", "뇌우",
        "알 수 없음", "체감", "풍", "자외선", "습도", "비", "기압", "일출",
        "일몰", "낮음", "보통", "높음", "매우 높음", "위험", "시간 동기화 중",
        "지도 전 시간 동기화", "지도 다운로드 중...", "지도 오류 (%d)",
        "30초 후 재시도", "지도 초기화 오류 (%d)", "시리얼 로그 확인",
        "지도 비활성화", "GPS 없음", "낙상!", "경보!", "도움이 필요합니다!",
        "WiFi 테스트", "설정 확인", "연결 중...", "연결됨", "SSID", "IP",
        "SSID 없음", "연결 실패", "연결 끊김", "연결 끊김", "언어를 변경할까요?",
        "예", "아니요", "오늘", "일", "월", "화", "수", "목", "금", "토",
        "취소", "알람 시계", "ON", "OFF", "1선택 2전환 3설정", "울림",
        "+ 알람 추가", "날짜 설정", "시간 설정", "1:+1 HOLD:-1 2:다음",
        "먼저 시간 동기화", "미래 날짜를 설정하세요", "1:+1 HOLD:-1 2:저장", "년",
        "월", "일", "시", "분", "초", "STOP", "5분 후 알람", "DEL",
        "DELETE ALARM?", "1:선택 2:확인", "HOLD: DEL", "3:취소"
    },
    {
        "跌倒偵測", "安全守護系統", "初始化中...", "請確認 GPS",
        "尚未設定 WiFi", "檢查 WiFi 設定", "WiFi 已中斷", "重新連線中...",
        "WiFi 連線中...", "等待 WiFi 載入地圖", "WiFi 已連線", "地圖準備中...",
        "GPS 已中斷",         "GPS 搜尋中...", "時間", "秒", "分", "請移至戶外定位",
        "GPS 已定位", "WiFi 準備中...", "智慧手錶", "功能選單", "地圖", "天氣",
        "語言", "英文", "日文", "韓文", "繁體中文", "簡體中文", "地圖類型",
        "OpenStreetMap", "台灣地圖", "目前天氣",
        "未來 6 小時", "7 日預報", "等待 GPS", "等待 WiFi", "天氣載入中",
        "天氣取得失敗",
        "晴天", "大致晴朗", "晴時多雲", "陰天", "起霧", "下雨", "下雪",
        "雷雨", "未知", "體感", "風", "紫外線", "濕度", "雨", "氣壓",
        "日出", "日落", "低", "中", "高", "很高", "極高", "同步網路時間中",
        "載入地圖前需校時", "下載地圖中...", "地圖錯誤 (%d)",
        "30 秒後重試", "地圖初始化錯誤 (%d)", "查看序列埠記錄",
        "地圖功能停用", "GPS 無定位", "跌倒!", "警報!", "需要協助!",
        "WiFi 測試", "檢查設定", "連線中...", "已連線", "SSID", "IP",
        "找不到 SSID", "連線失敗", "連線已中斷", "已中斷", "確定切換語言?",
        "是", "否", "今天", "日", "一", "二", "三", "四", "五", "六", "取消",
        "鬧鐘", "已開", "已關", "1:NEXT 2:切換 3:編", "響鈴!", "+ 新增鬧鐘",
        "設定日期", "設定時間", "短+1 HOLD:-1 雙擊NEXT", "請先同步時間",
        "請設定未來時間", "短+1 HOLD:-1 雙擊SAVE", "年", "月", "日", "時", "分",
        "秒", "STOP", "SNOOZE 5分鐘", "DEL", "DELETE ALARM?",
        "1:選 2:確認", "HOLD: DEL", "三擊取消"
    },
    {
        "跌倒检测", "安全守护系统", "正在初始化...", "请检查 GPS",
        "尚未设置 WiFi", "检查 WiFi 设置", "WiFi 已断开", "正在重新连接...",
        "正在连接 WiFi...", "等待 WiFi 加载地图", "WiFi 已连接", "正在准备地图...",
        "GPS 已断开",         "正在搜索 GPS...", "时间", "秒", "分", "请移至户外定位",
        "GPS 已定位", "正在准备 WiFi...", "智能手表", "功能菜单", "地图", "天气",
        "语言", "英语", "日语", "韩语", "繁体中文", "简体中文", "地图类型",
        "OpenStreetMap", "台湾地图", "当前天气",
        "未来 6 小时", "7 天预报", "等待 GPS", "等待 WiFi", "天气加载中",
        "天气获取失败",
        "晴天", "大致晴朗", "晴间多云", "阴天", "雾", "雨", "雪", "雷雨",
        "未知", "体感", "风", "紫外线", "湿度", "雨", "气压", "日出", "日落",
        "低", "中", "高", "很高", "极高", "正在同步网络时间",
        "加载地图前需校时", "正在下载地图...", "地图错误 (%d)",
        "30 秒后重试", "地图初始化错误 (%d)", "查看串口日志", "地图已禁用",
        "GPS 无定位", "跌倒!", "警报!", "需要帮助!", "WiFi 测试", "检查设置",
        "正在连接...", "已连接", "SSID", "IP", "找不到 SSID", "连接失败",
        "连接已断开", "已断开", "确认切换语言?", "是", "否", "今天", "日",
        "一", "二", "三", "四", "五", "六", "取消", "闹钟", "闹钟已开",
        "闹钟已关", "1:NEXT 2:切换 3:编", "响铃!", "+ 新增闹钟", "设置日期",
        "设置时间", "短+1 HOLD:-1 双击NEXT", "请先同步时间", "请设置未来时间",
        "短+1 HOLD:-1 双击SAVE", "年", "月", "日", "时", "分", "秒", "STOP",
        "SNOOZE 5分钟", "DEL", "DELETE ALARM?", "1:选 2:确认",
        "HOLD: DEL", "三击取消"
    }
};

static_assert(sizeof(UI_TEXT) / sizeof(UI_TEXT[0]) == LANGUAGE_COUNT,
              "UI text must be defined for every language");

inline const char *text(Language language, TextId id) {
  uint8_t languageIndex = static_cast<uint8_t>(language);
  if (languageIndex >= LANGUAGE_COUNT) {
    languageIndex = static_cast<uint8_t>(Language::English);
  }
  return UI_TEXT[languageIndex][static_cast<uint8_t>(id)];
}

inline const char *languageName(Language language) {
  switch (language) {
    case Language::Japanese:
      return "日本語";
    case Language::Korean:
      return "한국어";
    case Language::TraditionalChinese:
      return "繁體中文";
    case Language::SimplifiedChinese:
      return "简体中文";
    case Language::English:
    default:
      return "English";
  }
}

inline const char *languageOptionName(Language choice, Language activeLanguage) {
  TextId id = TextId::LanguageEnglish;
  switch (choice) {
    case Language::Japanese:
      id = TextId::LanguageJapanese;
      break;
    case Language::Korean:
      id = TextId::LanguageKorean;
      break;
    case Language::TraditionalChinese:
      id = TextId::LanguageTraditionalChinese;
      break;
    case Language::SimplifiedChinese:
      id = TextId::LanguageSimplifiedChinese;
      break;
    case Language::English:
    default:
      break;
  }
  return text(activeLanguage, id);
}

} // namespace TftDisplay
