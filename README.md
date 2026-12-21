# 智慧跌倒偵測系統（PlatformIO）

這個專案使用 ESP32、MPU6050、GPS、ST7735 TFT 與警報硬體偵測跌倒。ESP32 透過 Wi-Fi／MQTT 將資料上傳至 Adafruit IO；網站可透過網際網路讀取雲端資料，也可用 Web Bluetooth 直接接收 ESP32 即時資料。若 ESP32 的 Adafruit IO 連線未啟動，且瀏覽器已連線 BLE 與 AIO，網站會每 30 秒把最新資料轉送到雲端，讓其他裝置也能讀取。
目前 `src/main.cpp` 的 `WIFI_TEST_MODE` 預設為 `0`，即完整跌倒偵測流程。開機動畫與 GPS 定位進度完成後，韌體先顯示手錶主頁並啟動 Wi-Fi；Wi-Fi 校時完成 5 秒後，若仍停留在主頁且沒有按鍵操作，才初始化 BLE，避免和功能選單切換同時配置資源。BLE 日誌佇列與工作只在 BLE 用戶端連線後建立；網站可連線此 BLE 服務接收即時資料。Wi-Fi 校時完成後才啟動天氣／雲端工作。若要使用獨立的 Wi-Fi／手錶介面測試模式，將 `WIFI_TEST_MODE` 設為 `1`；Wi-Fi 連線後會進入主頁，不會立即初始化地圖，需從功能選單選擇地圖類型並確認後才下載圖磚。曾連線後若 Wi-Fi 中斷，會顯示 `WiFi Disconnected` 並持續重連；完整模式地圖期間 GPS 失效會顯示 `PLEASE FIX GPS...`，GPS 恢復後會重新載入當前位置。

地圖快取與背景工作會延後到 GPS 有效、Wi-Fi 已連線且網路校時完成後才初始化；PNG 解碼器則等圖磚下載完成、需要解碼時才從 heap 配置，保留 TLS 握手所需記憶體。網站「ESP32 序列訊息」只會顯示使用者主動連接的 USB 序列埠訊息；`最新地圖訊息` 欄位會保留最近一筆地圖相關輸出。若 PNG 解碼器配置失敗（LCD 顯示 `Map Init Error (12)`），USB 序列埠會列出解碼器需求記憶體、可用 heap 與最大連續區塊。韌體每 30 秒重試一次。若需暫時停用地圖隔離 Wi-Fi 問題，可將 `src/tft_display.cpp` 的 `OSM_MAP_ENABLED` 設為 `0`；LCD 會顯示 `Map test disabled`，GPS、MPU6050、BLE 與 Wi-Fi 仍會運作。

## TFT 接線與畫面

使用直向 128×160、SPI 介面的 ST7735 TFT（無觸控）。目前韌體預設接腳如下：

| TFT | ESP32 |
|---|---:|
| VCC | 依模組規格接 3.3V 或 5V |
| GND | GND |
| SCK / CLK | GPIO 18 |
| MOSI / SDA | GPIO 23 |
| CS | GPIO 21 |
| DC / A0 | GPIO 22 |
| RST / RES | GPIO 14 |
| BL / LED | 依模組規格接電源；不要直接接 ESP32 GPIO |

完整模式開機後蜂鳴器先提示一聲，再播放原本的行走逐格動畫；人物和標題一起入場、在中央行走 4 秒後離場，接著播放 GPS 搜尋動畫。首次定位成功會嗶兩聲並顯示 3 秒進度條；完成後先顯示 Wi-Fi 連線等待畫面，連線成功提示三聲後才進入地圖載入。台灣地區先顯示魯地圖底圖，再於背景補載內政部等高線；其他地區使用 OpenStreetMap。地圖以目前 GPS 座標為中心顯示定位標記，底部列出六位小數的經緯度；地圖縮放固定。

Wi-Fi 測試模式在三聲提示後顯示手錶主頁，背景使用藍色地平線照片；長按 GPIO32 開啟功能選單，短按切換 `MAP`／`WEATHER`／`LANGUAGE`／`ALARM`，雙擊選取進入。選單選取框在進入及切換選項時播放彈跳動畫；地圖類型選單同樣需雙擊確認載入。`MAP` 可選 `OpenStreetMap` 或 `Taiwan Rudy`；`WEATHER` 開啟天氣頁，短按循環「目前天氣／未來 6 小時／7 日預報」，雙擊立即更新，長按返回功能選單。鬧鐘有六組一次性排程：短按選下一組、雙擊切換啟用、三擊新增或覆蓋編輯；編輯時短按欄位加一、長按減一、雙擊前進欄位或儲存、三擊取消。長按已設定的鬧鐘會開啟刪除確認。響鈴時先播放三連音，確認卡可選擇停止或貪睡五分鐘；短按切換選項、雙擊確認。鬧鐘開關與確認卡採用緩動滑動／收合動畫，排程保存在 ESP32 NVS。地圖畫面長按返回主頁。`LANGUAGE` 提供英文、日文、韓文、繁體中文及簡體中文；選單與 YES／NO 確認頁沿用目前語言，按鈕文字置中。只有雙擊 YES 才會立即切換整個 TFT 介面並將偏好保存至 ESP32 NVS，NO 則保留原語言。語言畫面使用 128×160 背景圖及內嵌 CJK 字型。螢幕不顯示按鍵操作提示。衛星圖採用 Esri ArcGIS World Imagery，快取為 JPEG 並在 ESP32 上縮小解碼，以減少工作記憶體需求。

天氣目前頁以深色天空背景、醒目溫度、動態天氣圖示和雙欄分列資訊卡呈現天氣狀況、體感、濕度、降雨、氣壓、風速／風向／陣風、紫外線指數及日出日落，避免不同語言的標籤與數值互相覆蓋；圖示依晴、雲、雨、雪、霧及雷雨天氣代碼切換。未來 6 小時頁以六列方式呈現時段、天氣圖示、溫度、相對溫度位置及降雨機率；7 日頁則以星期、圖示、最低／最高溫範圍條及降雨機率分列顯示。完整模式只使用 GPS 接收器提供的有效實際座標查詢所在地天氣，不使用固定或模擬座標；Wi-Fi 測試模式不提供 GPS 天氣查詢。主選單、地圖選擇、天氣分頁及其他畫面切換會播放文字滑入／滑出與色彩掃描轉場；跌倒警報仍優先顯示。螢幕不列印短按、雙擊或長按等操作提示。一般每 10 分鐘更新，位置移動約 2 公里後可提前更新（兩次查詢至少間隔 1 分鐘）。未定位或 Wi-Fi 未連線時會顯示對應狀態。天氣查詢使用 Open-Meteo，並透過 HTTPS 傳送 GPS 座標以取得當地天氣。

TFT 初始化、彩色畫面繪製、動畫與轉場集中在 `src/tft_display.cpp`，其介面與畫面狀態定義在 `include/tft_display.h`；畫面繪圖節奏上限約 30 FPS，手錶主頁只重繪時鐘文字下方的背景區域，避免每秒全螢幕重畫造成閃爍；GPS 與其他系統流程仍由 `src/main.cpp` 管理。Wi-Fi 測試模式的主迴圈延遲為 10 ms，按鍵雙擊辨識時間為 220 ms、長按門檻為 600 ms，以兼顧按鍵反應與系統穩定。

GPS 模組使用 UART2、9600 baud；韌體設定為 ESP32 GPIO 16 接 GPS TX（ESP32 RX2），GPIO 17 接 GPS RX（ESP32 TX2），並連接共地與符合模組規格的電源。GPS 尚未定位時會持續搜尋、不設逾時；搜尋超過 60 秒後以「X 分 Y 秒」顯示等待時間。定位成功並完成 3 秒進度畫面後才開始 Wi-Fi 連線與網路校時，再透過 HTTPS 取得即時地圖。台灣的魯地圖與等高線圖磚分別由 Happyman 地圖服務及內政部 NLSC 提供；其他地區使用 OpenStreetMap。圖磚回應會檢查影像類型與檔案簽章，避免把服務錯誤頁當成地圖快取；圖磚快取在 ESP32 的 SPIFFS 分割區，空間不足時會移除較舊的快取；首次掛載失敗時會格式化 SPIFFS 分割區。畫面背景與動畫嵌入韌體，不需要 SD 卡。

取得地圖圖磚時，ESP32 會向地圖服務請求目前座標附近的圖磚，因此地圖服務可推知裝置所在的大致區域。若已設定 Adafruit IO，ESP32 也會將 GPS 座標上傳到雲端；手機網站從 Adafruit IO 讀取座標並更新網站地圖。網站與 TFT 顯示相同位置，但各自載入地圖，不會同步地圖圖磚樣式或縮放。

若 TFT 初始化失敗，序列埠會顯示錯誤訊息。地圖載入失敗時，TFT 會保留目前座標並顯示連線／圖磚錯誤，背景每 30 秒重試但不反覆切換畫面；序列埠也會輸出地圖錯誤代碼。地圖 HTTPS 使用 ESP32 Arduino 核心內建 CA 憑證包驗證伺服器憑證；圖磚連線錯誤 2 會額外列出主機、DNS 結果、TLS 錯誤與網路時間，方便區分 DNS、連線或憑證問題。圖磚錯誤 7 代表 SPIFFS 圖檔或快取資訊檔建立／寫入失敗，序列埠會指出是哪個檔案及快取使用量。

## 跌倒感測與警報

MPU6050 使用獨立的 Wire1 I2C 匯流排，由獨立背景工作每 20 ms 取樣並判斷跌倒，因此 Wi-Fi／雲端等待或主迴圈其他工作不會中斷取樣；加速度合向量達到或超過 `3.5 g` 時觸發警報。警報會鎖定，直到按下實體解除按鈕或從網站經 Adafruit IO 或 BLE 送出 `CLEAR`。網站也能透過 Adafruit IO 或 BLE 送出 `SOS` 手動觸發警報。警報期間兩顆 LED 交替閃爍，蜂鳴器播放循環提示音。

網站與韌體不提供台北測試定位或 GPS 模擬命令；地圖、天氣與網站座標只會使用有效的實際 GPS 定位。

| 元件 | ESP32 接腳 |
|---|---:|
| MPU6050 SDA / SCL（Wire1） | GPIO 5 / GPIO 4 |
| 警報 LED A / B | GPIO 25 / GPIO 33 |
| 有源蜂鳴器 | GPIO 26 |
| 解除按鈕（另一端接 GND） | GPIO 32 |

MPU6050 無法初始化時，韌體會在序列埠回報錯誤並停用感測器警報；GPS、韌體 BLE 服務（定位後）與雲端功能仍可使用。

## 先準備 Adafruit IO

Adafruit IO 是用來暫存 ESP32 上傳資料的雲端服務。手機網站從這裡讀取資料，
所以 ESP32 和手機不必在同一個 Wi-Fi 網路。

1. 到 Adafruit IO 登入或建立帳號。
2. 建立下列 feeds（可把 feed 想成雲端的一個資料欄位），名稱要完全相同：
   - `fall-latitude`：緯度
   - `fall-longitude`：經度
   - `fall-gps-valid`：GPS 資料是否有效
   - `fall-alarm`：警報狀態
   - `fall-command`：傳給 ESP32 的指令
   - `fall-accel-x-g`：X 軸加速度（單位 g）
   - `fall-accel-y-g`：Y 軸加速度（單位 g）
   - `fall-accel-z-g`：Z 軸加速度（單位 g）
   - `fall-gyro-x-dps`：X 軸角速度（度／秒）
   - `fall-gyro-y-dps`：Y 軸角速度（度／秒）
   - `fall-gyro-z-dps`：Z 軸角速度（度／秒）
   - `fall-temperature-c`：MPU6050 溫度（°C）
3. 找到 Adafruit IO 帳號名稱和 AIO Key（帳號金鑰）。之後要分別填到 ESP32 設定檔和手機網站。

## 設定 ESP32 並上傳程式

1. 在 VS Code 開啟這個專案資料夾，並安裝 PlatformIO IDE 擴充套件。
2. 在專案的 `include` 資料夾中，把 `secrets.h.example` 複製一份，並將複本命名為 `secrets.h`。
   請編輯 `secrets.h`，把四個空白引號填上資料：
   - `SMART_FALL_WIFI_SSID`：手機熱點名稱
   - `SMART_FALL_WIFI_PASSWORD`：手機熱點密碼
   - `SMART_FALL_AIO_USERNAME`：Adafruit IO 帳號名稱
   - `SMART_FALL_AIO_KEY`：Adafruit IO 的 AIO Key
   
   例如：`#define SMART_FALL_WIFI_SSID "我的熱點名稱"`。引號要保留。
   `secrets.h` 放有密碼和金鑰，不要傳給別人或公開。
3. 手機熱點請使用 2.4 GHz，並保持熱點和行動網路開啟。
4. 用 USB 將 ESP32 接到電腦，在 PlatformIO 按 **Build** 編譯，再按 **Upload** 上傳程式。
5. 上傳成功後，ESP32 會依序上傳 GPS、警報及 MPU6050 的三軸加速度、角速度與溫度，約每 28 秒完成一輪。BLE 直接連線時，網站畫面約每 0.5 秒更新；若 ESP32 未連上 Adafruit IO，網站會在 BLE 連線期間每 30 秒代為轉送資料。瀏覽器必須保持開啟並能連上網際網路，BLE 才能代傳。

### Wi-Fi 單項測試

`WIFI_TEST_MODE` 預設為 `0`，即開機啟動完整系統：BLE 與跌倒感測背景工作會啟動，GPS 持續搜尋；定位後顯示 3 秒進度，再開始 Wi-Fi 連線。若將 `src/main.cpp` 的 `WIFI_TEST_MODE` 手動設為 `1`，則只進入 Wi-Fi／手錶介面測試，不會啟動 GPS、MPU6050、BLE 或雲端功能，也不會使用模擬座標。完整模式下 GPS 曾定位後若失聯，LCD 會優先顯示 `GPS DISCONNECTED` / `PLEASE FIX GPS...`，跌倒警報仍保持最高顯示優先權。

## 用手機網站查看

1. 用手機開啟已透過 HTTPS 發佈的網站；手機需能連上網際網路。
2. 在「Adafruit IO 遠端連線」輸入 Adafruit IO 帳號名稱和 AIO Key，再按「連線雲端」。成功後帳號與金鑰會保存在此瀏覽器的 `localStorage`；下次登入網站進入儀表板時會自動填入並連線。若更換金鑰，輸入新金鑰並成功連線即可更新記錄；按「清除記住的帳號與金鑰」會清除記錄並中斷雲端連線。
3. 網站每 15 秒透過網際網路讀取 Adafruit IO。ESP32 可用 Wi-Fi 上傳；若要附近即時同步，按「連接 ESP32 藍牙」，選取 `ESP32_Fall_Monitor`。BLE 會直接更新目前網站；若 ESP32 未連上 Adafruit IO，已連線 AIO 的網站會每 30 秒代傳最新讀值，讓其他裝置可遠端查看。代傳期間需保持此網頁開啟及網路連線。可在儀表板按「發送 SOS 求救」或「解除警報」透過 BLE（已連線時優先）或雲端控制警報。

### 安裝成手機 App

網站已設定 `manifest.json`、Service Worker 與 App 圖示。若要發佈到 GitHub Pages，將專案推送到 `main`／`master` 分支，或在 GitHub Actions 手動執行「Deploy website to GitHub Pages」，並在 Repository Settings → Pages 將來源設為 **GitHub Actions**。部署流程只會發佈 `index.html`、`manifest.json`、`sw.js` 和圖示，不會發佈韌體原始碼或 `include/secrets.h`。

部署完成後，用 Android Chrome 開啟 GitHub Pages 網址，從瀏覽器選單點選「安裝應用程式」或「加到主畫面」。Service Worker 需在 HTTPS 網址（或 localhost）才能註冊。

網站會在收到有效 ESP32 座標後，將座標傳給 OpenStreetMap Nominatim 解析中文地區名稱；地址資料由 OpenStreetMap 提供。AIO Key 以明文保存在瀏覽器本機儲存空間，並會隨網站對 Adafruit IO 的 API 要求傳送；它不會寫入網站原始碼或 GitHub，但同一網站的 JavaScript 可讀取。請只在自己的裝置上使用，勿在共用裝置保存，也不要在公開或不受信任的網站輸入個人金鑰。
首次進入登入畫面前，會先播放火箭升空；第一人稱座艙連續搖晃 10 秒，第 3 秒起出現流星／隕石，接著穩定飛行 5 秒，再縮小切回太空外景。火箭飛遠離場後，鏡頭與地球背景同步放大，並無縫轉場至登入畫面。登入成功後另有蟲洞過場，再進入監測儀表板。

若只讀取 Adafruit IO 雲端，手機網站只要能上網即可，不必連藍牙；若要 BLE 即時同步，手機需在 ESP32 附近並使用支援 Web Bluetooth 的 HTTPS 瀏覽器。BLE 代傳至 AIO 時，手機需同時連上網路、完成網站 AIO 登入並保持頁面開啟。網站登入畫面「記住帳號」只記住網站登入帳號，與 Adafruit IO 帳密分開；AIO 帳密在成功連線後由網站存入 `localStorage`，下次登入進入儀表板時自動連線。可在 Adafruit IO 卡片按「中斷雲端」暫停同步，或按「清除記住的帳號與金鑰」移除本機資料。

## 序列埠監控（可選）

USB 序列埠每秒輸出一次系統狀態快照，包含 Wi-Fi 狀態碼／IP／訊號強度、GPS 定位與座標、MPU6050 三軸加速度／角速度／溫度、BLE、警報、校時及 Adafruit IO 狀態；另會輸出重置原因、可用記憶體，以及地圖工作完成後的堆疊水位，協助診斷完整模式重啟。韌體 BLE 連線時的狀態快照也會列出本次開機的重置原因及記憶體狀態。Wi-Fi 狀態碼 `254` 代表 STA 無線介面已停止，韌體會重新啟動介面並重試。手機網站不會讀取 BLE 日誌；序列埠監控不是手機網站讀取雲端資料的必要步驟。

1. 用 USB 資料線將 ESP32 接到電腦。
2. 在電腦使用最新版 Chrome 或 Edge，透過 VS Code Live Server 開啟網站。
3. 按「ESP32 序列訊息」中的「連接 ESP32 序列埠」，選擇 ESP32 的 COM 埠。
4. 如果看不到開機訊息，連線後按 ESP32 的 EN／Reset 按鈕。

序列埠監控使用 115200 baud。開機會輸出可讀的重置原因；Wi-Fi 啟動前後、Wi-Fi 連線後及 BLE 初始化前後會輸出可用 heap、最低可用 heap 與最大連續區塊，系統狀態快照也會標示 BLE 是否尚未啟動。韌體僅釋放未使用的 Classic Bluetooth 控制器記憶體，保留 BLE；BLE 控制器與服務仍會使用 RAM，因此不能保證啟用藍牙完全不占動態記憶體。`Brownout` 代表偵測到低電壓重置；`Panic / exception` 則表示程式發生例外，應搭配重啟前的記憶體記錄判讀。序列記錄能協助區分問題，但無法取代實際供電電壓量測。

連接前要先關閉 PlatformIO 的 Monitor，因為同一個 COM 埠
不能同時被兩個程式使用。手機瀏覽器通常不支援此序列埠功能。

## 目前程式狀態

- 已啟用：完整韌體支援 GPS UART2、MPU6050 跌倒判斷、BLE 即時感測資料與 SOS／解除指令、LED／蜂鳴器警報、Adafruit IO 即時資料上傳，以及 ST7735 地圖顯示。手機網站可透過 BLE 即時同步，也能透過 Adafruit IO 遠端讀取；ESP32 雲端連線未啟動時，已連線 BLE 與 AIO 的網站會代為轉送資料。完整模式自動使用台灣魯地圖／等高線或其他地區 OpenStreetMap；測試模式可選 OpenStreetMap、魯地圖或 Esri 衛星圖。
- 手機網站支援 Web Bluetooth 直接同步 ESP32 即時資料，也支援 Adafruit IO 遠端同步；BLE 已連線時，控制命令優先透過 BLE 傳送。若 ESP32 的 AIO 連線中斷，網站可在 BLE 連線期間代為轉送資料至 Adafruit IO。
- 若尚未建立 Adafruit IO 加速度、角速度或溫度 feeds，網站會略過尚不存在的選用感測資料；需建立對應 feeds 才能透過雲端查看這些數值。
- PlatformIO 編譯的程式是 `src/main.cpp`。

系統硬體接腳：

| 元件 | ESP32 接腳 |
|---|---:|
| MPU6050 SDA / SCL（Wire1） | GPIO 5 / GPIO 4 |
| 警報 LED A / B | GPIO 25 / GPIO 33 |
| 有源蜂鳴器 | GPIO 26 |
| 解除按鈕（另一端接 GND） | GPIO 32 |
| TFT SCK / MOSI / CS / DC / RST | GPIO 18 / 23 / 21 / 22 / 14 |
