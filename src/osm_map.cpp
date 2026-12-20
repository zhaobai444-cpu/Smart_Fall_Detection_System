#include "osm_map.h"
#include "https_request_lock.h"

#include <PNGdec.h>
#include <TJpg_Decoder.h>
#include <SPIFFS.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <esp_heap_caps.h>
#include <climits>
#include <math.h>
#include <new>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace OsmMap {
namespace {

static constexpr int16_t TILE_SIZE = 256;
static constexpr int16_t JPEG_TILE_SIZE = TILE_SIZE / 2;
static constexpr int16_t VIEW_WIDTH = MAP_WIDTH;
static constexpr int16_t VIEW_HEIGHT = MAP_HEIGHT;
static constexpr size_t MAX_TILE_PNG_BYTES = 192 * 1024;
static constexpr size_t MAX_TILE_JPEG_BYTES = 64 * 1024;
static constexpr uint32_t DEFAULT_CACHE_TTL_SECONDS = 7 * 24 * 60 * 60;

enum class TileLayer : uint8_t {
  OpenStreetMap,
  Rudy,
  Satellite,
  Contours
};

struct TileRequest {
  double latitude;
  double longitude;
  double centerX;
  double centerY;
  int32_t tileX;
  int32_t tileY;
  uint8_t zoom;
  MapType mapType;
};

struct RenderTile {
  int64_t tileX;
  int64_t tileY;
  TileLayer layer;
  bool contours;
};

static constexpr uint8_t MAX_RENDER_TILES = 4;

QueueHandle_t requestQueue = nullptr;
volatile Status currentStatus = Status::Unavailable;
volatile int currentError = 0;
int32_t requestedTileX = -1;
int32_t requestedTileY = -1;
uint8_t requestedZoom = 0;
MapType requestedMapType = MapType::Automatic;
int64_t rasterStartX = 0;
int64_t rasterStartY = 0;
int64_t decodingTileX = 0;
int64_t decodingTileY = 0;
bool decodingContours = false;
Adafruit_ST7735* activeDisplay = nullptr;
int16_t renderOriginX = 0;
int16_t renderOriginY = 0;
uint8_t renderMagnification = 1;
uint16_t outputLine[VIEW_WIDTH];
RenderTile renderTiles[MAX_RENDER_TILES] = {};
uint8_t renderTileCount = 0;
volatile bool rasterHasContours = false;
volatile uint32_t rasterRevision = 0;
portMUX_TYPE renderTilesMux = portMUX_INITIALIZER_UNLOCKED;
PNG* tileDecoder = nullptr;
File decoderFile;
WiFiClientSecure tileClient;

void drawOutputRun(int16_t startX, int16_t endX, int16_t screenY,
                   int16_t scale) {
  if (activeDisplay == nullptr || startX < 0 || endX <= startX) return;
  for (int16_t row = 0; row < scale; ++row) {
    activeDisplay->drawRGBBitmap(
        renderOriginX + startX, renderOriginY + screenY + row,
        outputLine + startX, endX - startX, 1);
  }
}

void drawRasterLine(const uint16_t* rgb565, const uint8_t* alphaMask,
                    int16_t sourceRow) {
  if (activeDisplay == nullptr || sourceRow < 0 || sourceRow >= TILE_SIZE) {
    return;
  }
  const int16_t scale = renderMagnification == 1 ? 1 : 2;
  const int64_t sourceY =
      decodingTileY * TILE_SIZE + sourceRow - rasterStartY;
  if (sourceY < 0 || sourceY >= VIEW_HEIGHT) return;

  int64_t screenY = sourceY;
  int64_t cropLeft = 0;
  int64_t cropRight = VIEW_WIDTH;
  if (scale == 2) {
    const int64_t cropTop = VIEW_HEIGHT / 4;
    const int64_t cropBottom = cropTop + VIEW_HEIGHT / 2;
    if (sourceY < cropTop || sourceY >= cropBottom) return;
    screenY = (sourceY - cropTop) * 2;
    cropLeft = VIEW_WIDTH / 4;
    cropRight = cropLeft + VIEW_WIDTH / 2;
  }

  int16_t runStart = -1;
  int16_t runEnd = -1;
  for (int16_t x = 0; x < TILE_SIZE; ++x) {
    const int64_t sourceX =
        decodingTileX * TILE_SIZE + x - rasterStartX;
    const bool inView = sourceX >= cropLeft && sourceX < cropRight;
    const bool opaque =
        !decodingContours ||
        (alphaMask != nullptr &&
         (alphaMask[x >> 3] & static_cast<uint8_t>(0x80 >> (x & 7))) != 0);
    if (!inView || !opaque) {
      drawOutputRun(runStart, runEnd, static_cast<int16_t>(screenY), scale);
      runStart = -1;
      runEnd = -1;
      continue;
    }

    const int16_t screenX = static_cast<int16_t>(
        scale == 1 ? sourceX : (sourceX - cropLeft) * 2);
    if (runStart < 0) runStart = screenX;
    for (int16_t column = 0; column < scale; ++column) {
      outputLine[screenX + column] = rgb565[x];
    }
    runEnd = screenX + scale;
  }
  drawOutputRun(runStart, runEnd, static_cast<int16_t>(screenY), scale);
}

void drawPngLine(PNGDRAW* line) {
  if (line->iWidth != TILE_SIZE || line->y < 0 || line->y >= TILE_SIZE ||
      activeDisplay == nullptr) {
    return;
  }

  uint16_t rgb565[TILE_SIZE];
  tileDecoder->getLineAsRGB565(line, rgb565, PNG_RGB565_LITTLE_ENDIAN,
                               0xffffffff);
  uint8_t alphaMask[TILE_SIZE / 8];
  if (decodingContours) tileDecoder->getAlphaMask(line, alphaMask, 64);
  drawRasterLine(rgb565, decodingContours ? alphaMask : nullptr, line->y);
}

bool jpegOutputCallback(int16_t x, int16_t y, uint16_t w, uint16_t h,
                        uint16_t* bitmap) {
  if (bitmap == nullptr) return false;
  if (activeDisplay == nullptr) return true;
  const int16_t scale = renderMagnification == 1 ? 1 : 2;
  const int64_t cropTop = scale == 1 ? 0 : VIEW_HEIGHT / 4;
  const int64_t cropBottom =
      scale == 1 ? VIEW_HEIGHT : cropTop + VIEW_HEIGHT / 2;
  const int64_t cropLeft = scale == 1 ? 0 : VIEW_WIDTH / 4;
  const int64_t cropRight =
      scale == 1 ? VIEW_WIDTH : cropLeft + VIEW_WIDTH / 2;
  for (uint16_t blockY = 0; blockY < h; ++blockY) {
    for (uint16_t blockX = 0; blockX < w; ++blockX) {
      const int64_t sourceX =
          decodingTileX * TILE_SIZE + x + blockX - rasterStartX;
      const int64_t sourceY =
          decodingTileY * TILE_SIZE + y + blockY - rasterStartY;
      if (sourceX < cropLeft || sourceX >= cropRight ||
          sourceY < cropTop || sourceY >= cropBottom) continue;
      const int16_t screenX = static_cast<int16_t>(
          scale == 1 ? sourceX : (sourceX - cropLeft) * 2);
      const int16_t screenY = static_cast<int16_t>(
          scale == 1 ? sourceY : (sourceY - cropTop) * 2);
      const uint16_t color = bitmap[blockY * w + blockX];
      for (int16_t column = 0; column < scale; ++column) {
        for (int16_t row = 0; row < scale; ++row) {
          activeDisplay->drawPixel(
              renderOriginX + screenX + column,
              renderOriginY + screenY + row, color);
        }
      }
    }
  }
  return true;
}

bool decodeJpegTile(const String& path, int64_t tileX, int64_t tileY) {
  File file = SPIFFS.open(path, "r");
  if (!file || file.size() == 0 || file.size() > MAX_TILE_JPEG_BYTES) {
    if (file) file.close();
    return false;
  }
  const size_t imageSize = file.size();
  uint8_t* imageData = static_cast<uint8_t*>(malloc(imageSize));
  if (imageData == nullptr || file.read(imageData, imageSize) != imageSize) {
    if (imageData != nullptr) free(imageData);
    file.close();
    Serial.printf(
        "衛星圖 JPEG 載入記憶體不足或檔案讀取失敗：image=%u B, "
        "free heap=%u B, 最大連續區塊=%u B\n",
        static_cast<unsigned>(imageSize),
        static_cast<unsigned>(ESP.getFreeHeap()),
        static_cast<unsigned>(
            heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)));
    return false;
  }
  file.close();
  decodingTileX = tileX;
  decodingTileY = tileY;
  decodingContours = false;
  TJpgDec.setSwapBytes(false);
  TJpgDec.setCallback(jpegOutputCallback);
  const JRESULT result =
      TJpgDec.drawJpg(0, 0, imageData, static_cast<uint32_t>(imageSize));
  free(imageData);
  return result == JDR_OK;
}


void* openPngFile(const char* filename, int32_t* fileSize) {
  if (decoderFile) decoderFile.close();
  decoderFile = SPIFFS.open(filename, "r");
  if (!decoderFile) return nullptr;
  *fileSize = static_cast<int32_t>(decoderFile.size());
  return &decoderFile;
}

void closePngFile(void* handle) {
  File* file = static_cast<File*>(handle);
  if (file != nullptr) file->close();
}

int32_t readPngFile(PNGFILE* pngFile, uint8_t* buffer, int32_t length) {
  File* file = static_cast<File*>(pngFile->fHandle);
  return file == nullptr ? 0 : file->read(buffer, length);
}

int32_t seekPngFile(PNGFILE* pngFile, int32_t position) {
  File* file = static_cast<File*>(pngFile->fHandle);
  return file != nullptr && file->seek(position) ? 1 : 0;
}

bool decodeTile(const String& path, int64_t tileX, int64_t tileY,
                bool contours) {
  if (path.endsWith(".jpg")) {
    if (contours) return false;
    return decodeJpegTile(path, tileX, tileY);
  }
  if (tileDecoder == nullptr) {
    const size_t maxBlock =
        heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (maxBlock < sizeof(PNG) + 8192) {
      Serial.printf(
          "OSM PNG 解碼器安全攔截：需要 %u B，最大連續區塊僅 %u B\n",
          static_cast<unsigned>(sizeof(PNG)), static_cast<unsigned>(maxBlock));
      currentError = 12;
      return false;
    }
    tileDecoder = new (std::nothrow) PNG();
    if (tileDecoder == nullptr) {
      Serial.printf(
          "OSM PNG 解碼器配置失敗：需要 %u B，free heap=%u B，"
          "最大連續區塊=%u B，minimum free heap=%u B\n",
          static_cast<unsigned>(sizeof(PNG)),
          static_cast<unsigned>(ESP.getFreeHeap()),
          static_cast<unsigned>(
              heap_caps_get_largest_free_block(MALLOC_CAP_8BIT)),
          static_cast<unsigned>(ESP.getMinFreeHeap()));
      currentError = 12;
      return false;
    }
  }
  decodingTileX = tileX;
  decodingTileY = tileY;
  decodingContours = contours;
  if (tileDecoder->open(path.c_str(), openPngFile, closePngFile, readPngFile,
                        seekPngFile, drawPngLine) != PNG_SUCCESS) {
    delete tileDecoder;
    tileDecoder = nullptr;
    return false;
  }
  const bool supported =
      tileDecoder->getWidth() == TILE_SIZE &&
      tileDecoder->getHeight() == TILE_SIZE && !tileDecoder->isInterlaced();
  const bool decoded =
      supported && tileDecoder->decode(nullptr, PNG_CHECK_CRC) == PNG_SUCCESS;
  tileDecoder->close();
  delete tileDecoder;
  tileDecoder = nullptr;
  return decoded;
}

const char* tileHost(TileLayer layer) {
  switch (layer) {
    case TileLayer::Contours: return "wmts.nlsc.gov.tw";
    case TileLayer::Rudy: return "tile.happyman.idv.tw";
    case TileLayer::Satellite: return "server.arcgisonline.com";
    case TileLayer::OpenStreetMap: return "tile.openstreetmap.org";
  }
  return "tile.openstreetmap.org";
}

String tileRequestPath(TileLayer layer, uint8_t zoom, int32_t x, int32_t y) {
  if (layer == TileLayer::Rudy) {
    return String("/map/rudy/") + zoom + "/" + x + "/" + y + ".png";
  }
  if (layer == TileLayer::Contours) {
    return String("/wmts/MOI_CONTOUR_2/default/EPSG:3857/") + zoom + "/" +
           y + "/" + x;
  }
  if (layer == TileLayer::Satellite) {
    return String("/ArcGIS/rest/services/World_Imagery/MapServer/tile/") +
           zoom + "/" + y + "/" + x;
  }
  return String("/") + zoom + "/" + x + "/" + y + ".png";
}

String tilePath(TileLayer layer, uint8_t zoom, int32_t x, int32_t y) {
  const char* prefix = layer == TileLayer::Rudy
                           ? "r"
                           : layer == TileLayer::Contours
                                 ? "c"
                                 : layer == TileLayer::Satellite ? "s" : "o";
  const char* extension =
      layer == TileLayer::Satellite ? ".jpg" : ".png";
  return String("/m_") + prefix + "_" + zoom + "_" + x + "_" + y +
         extension;
}

size_t maxTileBytes(TileLayer layer) {
  return layer == TileLayer::Satellite ? MAX_TILE_JPEG_BYTES
                                      : MAX_TILE_PNG_BYTES;
}

bool hasValidImageSignature(File& image, bool jpeg) {
  const uint8_t pngSignature[] = {0x89, 'P', 'N', 'G', 0x0d, 0x0a, 0x1a, 0x0a};
  const uint8_t jpegSignature[] = {0xff, 0xd8, 0xff};
  const uint8_t* signature = jpeg ? jpegSignature : pngSignature;
  const size_t signatureSize = jpeg ? sizeof(jpegSignature)
                                    : sizeof(pngSignature);
  uint8_t actual[sizeof(pngSignature)];
  if (image.size() < signatureSize || !image.seek(0) ||
      image.read(actual, signatureSize) != signatureSize) {
    return false;
  }
  return memcmp(actual, signature, signatureSize) == 0;
}

String metaPath(const String& imagePath) {
  return imagePath + ".meta";
}

bool removeCacheFile(const String& path) {
  return !SPIFFS.exists(path) || SPIFFS.remove(path);
}

bool cacheExpired(const String& contents, time_t now) {
  long long created = 0;
  unsigned long ttl = 0;
  if (sscanf(contents.c_str(), "%lld,%lu", &created, &ttl) != 2 || created <= 0 ||
      ttl == 0 || now < created) {
    return true;
  }
  return static_cast<unsigned long long>(now - created) >= ttl;
}

bool readCache(const String& path, time_t now) {
  File meta = SPIFFS.open(metaPath(path), "r");
  if (!meta) return false;
  const String metadata = meta.readStringUntil('\n');
  meta.close();
  if (cacheExpired(metadata, now)) {
    removeCacheFile(path);
    removeCacheFile(metaPath(path));
    return false;
  }

  File image = SPIFFS.open(path, "r");
  const size_t maximumSize =
      path.endsWith(".jpg") ? MAX_TILE_JPEG_BYTES : MAX_TILE_PNG_BYTES;
  if (!image || image.size() == 0 || image.size() > maximumSize) {
    if (image) image.close();
    removeCacheFile(path);
    removeCacheFile(metaPath(path));
    return false;
  }
  const bool validSignature = hasValidImageSignature(image, path.endsWith(".jpg"));
  image.close();
  if (!validSignature) {
    removeCacheFile(path);
    removeCacheFile(metaPath(path));
    return false;
  }
  return true;
}

void removeExpiredCache(time_t now) {
  File root = SPIFFS.open("/");
  if (!root) return;

  File entry = root.openNextFile();
  while (entry) {
    String name = entry.name();
    if (!name.startsWith("/")) name = "/" + name;
    if (name.endsWith(".meta")) {
      const String metadata = entry.readStringUntil('\n');
      if (cacheExpired(metadata, now)) {
        entry.close();
        const String pngName = name.substring(0, name.length() - 5);
        removeCacheFile(pngName);
        removeCacheFile(name);
        entry = root.openNextFile();
        continue;
      }
    }
    entry.close();
    entry = root.openNextFile();
  }
  root.close();
}

bool saveCache(const String& path, time_t now, uint32_t ttlSeconds) {
  const String metadataPath = metaPath(path);
  char metadata[40];
  const int metadataLength = snprintf(
      metadata, sizeof(metadata), "%lld,%lu\n", static_cast<long long>(now),
      static_cast<unsigned long>(ttlSeconds));
  if (metadataLength <= 0 ||
      static_cast<size_t>(metadataLength) >= sizeof(metadata)) {
    return false;
  }

  File meta = SPIFFS.open(metadataPath, "w");
  if (!meta) {
    Serial.printf("SPIFFS 地圖快取資訊檔建立失敗：%s\n",
                  metadataPath.c_str());
    return false;
  }
  const size_t bytesWritten = meta.write(
      reinterpret_cast<const uint8_t*>(metadata),
      static_cast<size_t>(metadataLength));
  meta.flush();
  meta.close();

  File verification = SPIFFS.open(metadataPath, "r");
  const String savedMetadata =
      verification ? verification.readStringUntil('\n') : String();
  const size_t metadataSize = verification ? verification.size() : 0;
  if (verification) verification.close();
  const bool saved =
      bytesWritten == static_cast<size_t>(metadataLength) &&
      savedMetadata == String(metadata, metadataLength - 1);
  if (!saved) {
    Serial.printf(
        "SPIFFS 地圖快取資訊寫入失敗：%s, written=%d, size=%u, "
        "used=%u/%u B\n",
        metadataPath.c_str(), static_cast<int>(bytesWritten),
        static_cast<unsigned>(metadataSize),
        static_cast<unsigned>(SPIFFS.usedBytes()),
        static_cast<unsigned>(SPIFFS.totalBytes()));
    removeCacheFile(metadataPath);
  }
  return saved;
}

bool makeCacheSpace(size_t requiredBytes) {
  while (SPIFFS.totalBytes() - SPIFFS.usedBytes() < requiredBytes) {
    File root = SPIFFS.open("/");
    if (!root) return false;

    String oldestMetadataPath;
    long long oldestCreated = LLONG_MAX;
    File entry = root.openNextFile();
    while (entry) {
      String name = entry.name();
      if (!name.startsWith("/")) name = "/" + name;
      if (name.endsWith(".meta")) {
        const String metadata = entry.readStringUntil('\n');
        long long created = 0;
        unsigned long ttl = 0;
        if (sscanf(metadata.c_str(), "%lld,%lu", &created, &ttl) == 2 &&
            created > 0 && ttl > 0 &&
            created < oldestCreated) {
          oldestCreated = created;
          oldestMetadataPath = name;
        }
      }
      entry.close();
      entry = root.openNextFile();
    }
    root.close();
    if (oldestMetadataPath.length() == 0) return false;

    const String imagePath =
        oldestMetadataPath.substring(0, oldestMetadataPath.length() - 5);
    if (!removeCacheFile(imagePath) ||
        !removeCacheFile(oldestMetadataPath)) return false;
  }
  return true;
}

bool readChunkedBody(File& file, size_t& received, size_t maximumSize) {
  const unsigned long startedAt = millis();
  while (millis() - startedAt < 20000) {
    String sizeLine = tileClient.readStringUntil('\n');
    sizeLine.trim();
    const int extensionIndex = sizeLine.indexOf(';');
    if (extensionIndex >= 0) sizeLine.remove(extensionIndex);
    char* end = nullptr;
    const unsigned long chunkSize = strtoul(sizeLine.c_str(), &end, 16);
    if (end == sizeLine.c_str() || received > maximumSize ||
        chunkSize > maximumSize - received) {
      return false;
    }

    if (chunkSize == 0) {
      while (tileClient.connected()) {
        String trailer = tileClient.readStringUntil('\n');
        trailer.trim();
        if (trailer.length() == 0) break;
      }
      return true;
    }

    size_t chunkReceived = 0;
    while (chunkReceived < chunkSize &&
           millis() - startedAt < 20000) {
      const int available = tileClient.available();
      if (available <= 0) {
        if (!tileClient.connected()) return false;
        vTaskDelay(pdMS_TO_TICKS(1));
        continue;
      }

      uint8_t buffer[1024];
      const size_t requested = min(
          static_cast<size_t>(available),
          min(sizeof(buffer), static_cast<size_t>(chunkSize - chunkReceived)));
      const int bytesRead = tileClient.read(buffer, requested);
      if (bytesRead <= 0) continue;
      const size_t bytesWritten =
          file.write(buffer, static_cast<size_t>(bytesRead));
      if (bytesWritten != static_cast<size_t>(bytesRead)) return false;
      chunkReceived += static_cast<size_t>(bytesRead);
      received += static_cast<size_t>(bytesRead);
    }
    if (chunkReceived != chunkSize) return false;

    String terminator = tileClient.readStringUntil('\n');
    terminator.trim();
    if (terminator.length() != 0) return false;
  }
  return false;
}

bool downloadTile(TileLayer layer, uint8_t zoom, int32_t x, int32_t y,
                  String& path) {
  if (WiFi.status() != WL_CONNECTED || time(nullptr) < 1700000000) {
    currentError = 1;
    return false;
  }

    const char* host = tileHost(layer);
  const String requestPath = tileRequestPath(layer, zoom, x, y);
  const size_t maximumSize = maxTileBytes(layer);
  HttpsRequestLock::Guard httpsLock;
  if (!httpsLock.locked()) {
    Serial.println(F("[OSM] Could not acquire HTTPS request lock."));
    currentError = 2;
    return false;
  }
    if (heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) < 52000) {
    Serial.printf("[OSM] 連續記憶體不足 (%u B)，延後下載避免重啟。\n",
                  static_cast<unsigned>(
                      heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)));
    currentError = 12;
    return false;
  }
  currentError = 0;
  tileClient.stop();
  vTaskDelay(pdMS_TO_TICKS(50));
  tileClient.setInsecure();
  tileClient.setTimeout(12000);
  if (!tileClient.connect(host, 443)) {
    char tlsError[128] = {};
    const int tlsErrorCode = tileClient.lastError(tlsError, sizeof(tlsError));
    IPAddress resolvedAddress;
    const bool dnsResolved = WiFi.hostByName(host, resolvedAddress) == 1;
    const String ipText =
        dnsResolved ? resolvedAddress.toString() : String("unresolved");
    Serial.printf(
        "地圖 HTTPS 連線失敗：host=%s, DNS=%s, IP=%s, TLS=%d (%s), "
        "time=%lld, Wi-Fi RSSI=%d dBm\n",
        host, dnsResolved ? "OK" : "FAILED", ipText.c_str(), tlsErrorCode,
        tlsError, static_cast<long long>(time(nullptr)), WiFi.RSSI());
    tileClient.stop();
    currentError = 2;
    return false;
  }

  const size_t requestLineBytes =
      tileClient.printf("GET %s HTTP/1.1\r\n", requestPath.c_str());
  const size_t hostLineBytes = tileClient.printf("Host: %s\r\n", host);
  const size_t userAgentBytes = tileClient.print(
      F("User-Agent: Mozilla/5.0 (compatible; SmartFallWatch/1.0; +https://openstreetmap.org)\r\n"
        "Referer: https://openstreetmap.org"));
  const size_t acceptHeaderBytes = tileClient.print(
      layer == TileLayer::Satellite
          ? "Accept: image/jpeg,image/*,*/*;q=0.8\r\nConnection: close\r\n\r\n"
          : "Accept: image/png,image/*,*/*;q=0.8\r\nConnection: close\r\n\r\n");
  if (requestLineBytes == 0 || hostLineBytes == 0 || userAgentBytes == 0 ||
      acceptHeaderBytes == 0) {
    Serial.printf(
        "[OSM] HTTP request write failed: host=%s, path=%s, connected=%u\n",
        host, requestPath.c_str(), static_cast<unsigned>(tileClient.connected()));
    tileClient.stop();
    currentError = 3;
    return false;
  }

  // 等待伺服器回應標頭（首次 TLS 連線有時需稍等首個位元組）
  unsigned long waitHeaderStart = millis();
  while (tileClient.connected() && !tileClient.available() &&
         millis() - waitHeaderStart < 4000) {
    vTaskDelay(pdMS_TO_TICKS(10));
  }

  const String statusLine = tileClient.readStringUntil('\n');
  if (statusLine.indexOf(" 200 ") < 0) {
    String responseStatus = statusLine;
    responseStatus.trim();
    Serial.printf(
        "[OSM] HTTP tile response is not 200: host=%s, path=%s, status=%s, "
        "connected=%u\n",
        host, requestPath.c_str(),
        responseStatus.length() > 0 ? responseStatus.c_str() : "<empty>",
        static_cast<unsigned>(tileClient.connected()));
    tileClient.stop();
    currentError = 3;
    return false;
  }

  uint32_t contentLength = 0;
  uint32_t cacheTtl = DEFAULT_CACHE_TTL_SECONDS;
  bool hasContentLength = false;
  bool hasCacheTtl = false;
  bool isChunked = false;
  bool headersComplete = false;
  bool hasExpectedContentType = false;
  for (uint8_t headerCount = 0; headerCount < 32; ++headerCount) {
    String header = tileClient.readStringUntil('\n');
    header.trim();
    if (header.length() == 0) {
      headersComplete = true;
      break;
    }

    String lowerHeader = header;
    lowerHeader.toLowerCase();
    if (lowerHeader.startsWith("content-length:")) {
      contentLength = strtoul(header.c_str() + 15, nullptr, 10);
      hasContentLength = contentLength > 0;
    } else if (lowerHeader.startsWith("content-type:")) {
      hasExpectedContentType =
          layer == TileLayer::Satellite
              ? lowerHeader.indexOf("image/jpeg") >= 0
              : lowerHeader.indexOf("image/png") >= 0;
    } else if (lowerHeader.startsWith("transfer-encoding:") &&
               lowerHeader.indexOf("chunked") >= 0) {
      isChunked = true;
    } else if (lowerHeader.startsWith("cache-control:")) {
      const int maxAgeIndex = lowerHeader.indexOf("max-age=");
      if (maxAgeIndex >= 0) {
        const char* value = lowerHeader.c_str() + maxAgeIndex + 8;
        char* end = nullptr;
        const unsigned long parsed = strtoul(value, &end, 10);
        if (end != value) {
          cacheTtl = parsed;
          hasCacheTtl = true;
        }
      }
    }
  }

  if (!hasCacheTtl) cacheTtl = DEFAULT_CACHE_TTL_SECONDS;
  const time_t now = time(nullptr);
  if (!headersComplete || !hasExpectedContentType ||
      (!hasContentLength && !isChunked) ||
      (hasContentLength && contentLength > maximumSize)) {
    tileClient.stop();
    currentError = 4;
    return false;
  }

  removeExpiredCache(now);
  const size_t cacheReservation =
      (hasContentLength ? contentLength : maximumSize) + 512;
  if (!makeCacheSpace(cacheReservation)) {
    tileClient.stop();
    currentError = 5;
    return false;
  }

  path = tilePath(layer, zoom, x, y);
  File cachedImage = SPIFFS.open(path, "w");
  if (!cachedImage) {
    Serial.printf(
        "SPIFFS 地圖圖磚檔建立失敗：%s, used=%u/%u B\n",
        path.c_str(), static_cast<unsigned>(SPIFFS.usedBytes()),
        static_cast<unsigned>(SPIFFS.totalBytes()));
    tileClient.stop();
    currentError = 7;
    return false;
  }

  size_t received = 0;
  bool bodyComplete = false;
  if (isChunked) {
    bodyComplete = readChunkedBody(cachedImage, received, maximumSize);
  } else {
    const unsigned long startedAt = millis();
    while (received < contentLength && millis() - startedAt < 20000) {
      const int available = tileClient.available();
      if (available > 0) {
        uint8_t chunk[1024];
        const size_t requested = min(
            static_cast<size_t>(available),
            min(sizeof(chunk),
                static_cast<size_t>(contentLength - received)));
        const int bytesRead = tileClient.read(chunk, requested);
        if (bytesRead > 0) {
          const size_t bytesWritten =
              cachedImage.write(chunk, static_cast<size_t>(bytesRead));
          if (bytesWritten != static_cast<size_t>(bytesRead)) break;
          received += static_cast<size_t>(bytesRead);
        }
      } else if (!tileClient.connected()) {
        break;
      } else {
        vTaskDelay(pdMS_TO_TICKS(1));
      }
    }
    bodyComplete = received == contentLength;
  }
  tileClient.stop();
  cachedImage.flush();
  cachedImage.close();
  File verification = SPIFFS.open(path, "r");
  const bool validImage =
      verification && hasValidImageSignature(verification,
                                             layer == TileLayer::Satellite);
  if (verification) verification.close();
  if (!bodyComplete || !validImage) {
    removeCacheFile(path);
    currentError = 6;
    return false;
  }

  if (!saveCache(path, now, cacheTtl)) {
    removeCacheFile(path);
    currentError = 7;
    return false;
  }
  return true;
}

bool loadTile(TileLayer layer, uint8_t zoom, int32_t x, int32_t y,
              String& path) {
  const time_t now = time(nullptr);
  path = tilePath(layer, zoom, x, y);
  if (readCache(path, now)) return true;
  return downloadTile(layer, zoom, x, y, path);
}

bool isTaiwanCoordinate(double latitude, double longitude) {
  return latitude >= 20.0 && latitude <= 26.5 && longitude >= 118.0 &&
         longitude <= 123.5;
}

bool worldPixels(double latitude, double longitude, uint8_t zoom, double& x,
                 double& y) {
  if (!isfinite(latitude) || !isfinite(longitude) || zoom < 1 || zoom > 19) {
    return false;
  }
  latitude = constrain(latitude, -85.05112878, 85.05112878);
  longitude = constrain(longitude, -180.0, 180.0);
  const double worldSize = static_cast<double>(TILE_SIZE) * (1UL << zoom);
  const double latitudeRadians = latitude * PI / 180.0;
  x = (longitude + 180.0) / 360.0 * worldSize;
  y = (1.0 - asinh(tan(latitudeRadians)) / PI) / 2.0 * worldSize;
  return true;
}

int32_t wrapTileX(int64_t x, int32_t tileCount) {
  const int64_t wrapped = x % tileCount;
  return static_cast<int32_t>(wrapped < 0 ? wrapped + tileCount : wrapped);
}

void mapWorker(void*) {
  TileRequest request;
  for (;;) {
    if (xQueueReceive(requestQueue, &request, portMAX_DELAY) != pdTRUE) continue;

    const int64_t startX =
        static_cast<int64_t>(floor(request.centerX - VIEW_WIDTH / 2.0));
    const int64_t startY =
        static_cast<int64_t>(floor(request.centerY - VIEW_HEIGHT / 2.0));
    const int32_t tileCount = 1UL << request.zoom;
    const int64_t firstTileX = static_cast<int64_t>(floor(startX / 256.0));
    const int64_t lastTileX =
        static_cast<int64_t>(floor((startX + VIEW_WIDTH - 1) / 256.0));
    const int64_t firstTileY = static_cast<int64_t>(floor(startY / 256.0));
    const int64_t lastTileY =
        static_cast<int64_t>(floor((startY + VIEW_HEIGHT - 1) / 256.0));
    const bool taiwanMap =
        isTaiwanCoordinate(request.latitude, request.longitude);
    rasterStartX = startX;
    rasterStartY = startY;
    rasterHasContours = false;
    renderTileCount = 0;
    bool complete = true;

    for (int64_t tileY = firstTileY; tileY <= lastTileY && complete; ++tileY) {
      if (tileY < 0 || tileY >= tileCount) continue;
      for (int64_t tileX = firstTileX; tileX <= lastTileX; ++tileX) {
        const int32_t wrappedX = wrapTileX(tileX, tileCount);
        String path;
        TileLayer layer = TileLayer::OpenStreetMap;
        bool loaded = false;
        if (request.mapType == MapType::Satellite) {
          layer = TileLayer::Satellite;
          loaded = loadTile(layer, request.zoom, wrappedX,
                            static_cast<int32_t>(tileY), path);
        } else {
          const bool preferRudy =
              request.mapType == MapType::Rudy ||
              request.mapType == MapType::Automatic;
          if (preferRudy && taiwanMap) {
            loaded = loadTile(TileLayer::Rudy, request.zoom, wrappedX,
                              static_cast<int32_t>(tileY), path);
            if (loaded) layer = TileLayer::Rudy;
          }
          if (!loaded) {
            layer = TileLayer::OpenStreetMap;
            loaded = loadTile(layer, request.zoom, wrappedX,
                              static_cast<int32_t>(tileY), path);
          }
        }
        if (!loaded) {
          if (currentError == 0) currentError = 8;
          complete = false;
          break;
        }
        if (renderTileCount >= MAX_RENDER_TILES) {
          currentError = 8;
          complete = false;
          break;
        }
        RenderTile& renderTile = renderTiles[renderTileCount++];
        renderTile.tileX = tileX;
        renderTile.tileY = tileY;
        renderTile.layer = layer;
        renderTile.contours = false;
      }
    }

    if (complete) {
      bool contourAvailability[MAX_RENDER_TILES] = {};
      ++rasterRevision;
      currentError = 0;
      currentStatus = Status::Ready;

      for (uint8_t index = 0; index < renderTileCount; ++index) {
        const RenderTile& renderTile = renderTiles[index];
        if (renderTile.layer != TileLayer::Rudy) continue;

        String contourPath;
        const int errorBeforeContour = currentError;
        contourAvailability[index] =
            loadTile(TileLayer::Contours, request.zoom,
                     wrapTileX(renderTile.tileX, tileCount),
                     static_cast<int32_t>(renderTile.tileY), contourPath);
        currentError = errorBeforeContour;
      }

      bool hasLoadedContours = false;
      portENTER_CRITICAL(&renderTilesMux);
      for (uint8_t index = 0; index < renderTileCount; ++index) {
        renderTiles[index].contours = contourAvailability[index];
        hasLoadedContours = hasLoadedContours || contourAvailability[index];
      }
      rasterHasContours = hasLoadedContours;
      if (hasLoadedContours) ++rasterRevision;
      portEXIT_CRITICAL(&renderTilesMux);

      if (currentStatus == Status::Ready) currentError = 0;
    } else {
      Serial.print(F("地圖圖磚載入失敗，錯誤代碼："));
      Serial.println(currentError);
      currentStatus = Status::Error;
    }
    Serial.printf(
        "地圖工作資源：free heap=%u B, internal heap=%u B, "
        "最大 internal 區塊=%u B, 最低 free heap=%u B, "
        "stack watermark=%u\n",
                  static_cast<unsigned>(ESP.getFreeHeap()),
                  static_cast<unsigned>(heap_caps_get_free_size(
                      MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                  static_cast<unsigned>(heap_caps_get_largest_free_block(
                      MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)),
                  static_cast<unsigned>(ESP.getMinFreeHeap()),
                  static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
  }
}

int32_t locationTile(double latitude, double longitude, uint8_t zoom,
                     int32_t& tileX, int32_t& tileY, double& worldX,
                     double& worldY) {
  if (!worldPixels(latitude, longitude, zoom, worldX, worldY)) return -1;
  const int32_t tileCount = 1UL << zoom;
  tileX = wrapTileX(static_cast<int64_t>(floor(worldX / TILE_SIZE)), tileCount);
  tileY = constrain(static_cast<int32_t>(floor(worldY / TILE_SIZE)), 0,
                    tileCount - 1);
  return 0;
}

}  // namespace

bool begin() {
  if (!SPIFFS.begin(true)) {
    Serial.println(F("OSM 地圖快取檔案系統初始化失敗。"));
    currentError = 10;
    currentStatus = Status::Unavailable;
    return false;
  }
  requestQueue = xQueueCreate(1, sizeof(TileRequest));
  if (requestQueue == nullptr ||
      xTaskCreatePinnedToCore(mapWorker, "osm-map", 12288, nullptr, 1, nullptr,
                              0) != pdPASS) {
    Serial.println(F("OSM 地圖背景工作初始化失敗。"));
    currentError = 11;
    currentStatus = Status::Unavailable;
    return false;
  }
  currentStatus = Status::Idle;
  return true;
}

bool request(double latitude, double longitude, uint8_t zoom,
             MapType mapType) {
  if (currentStatus == Status::Unavailable ||
      currentStatus == Status::Loading) {
    return false;
  }

  TileRequest requestData = {};
  requestData.latitude = latitude;
  requestData.longitude = longitude;
  requestData.zoom = zoom;
  requestData.mapType = mapType;
  if (locationTile(latitude, longitude, zoom, requestData.tileX,
                   requestData.tileY, requestData.centerX,
                   requestData.centerY) != 0) {
    currentError = 9;
    currentStatus = Status::Error;
    return false;
  }

  if (xQueueSend(requestQueue, &requestData, 0) != pdTRUE) return false;
  requestedTileX = requestData.tileX;
  requestedTileY = requestData.tileY;
  requestedZoom = zoom;
  requestedMapType = mapType;
  currentError = 0;
  currentStatus = Status::Loading;
  return true;
}

bool hasTileFor(double latitude, double longitude, uint8_t zoom,
                MapType mapType) {
  int32_t tileX;
  int32_t tileY;
  double worldX;
  double worldY;
  if (locationTile(latitude, longitude, zoom, tileX, tileY, worldX, worldY) !=
      0) {
    return false;
  }
  return tileX == requestedTileX && tileY == requestedTileY &&
         zoom == requestedZoom && mapType == requestedMapType;
}

const char* mapTypeName(MapType mapType) {
  switch (mapType) {
    case MapType::OpenStreetMap: return "OpenStreetMap";
    case MapType::Rudy: return "Rudy";
    case MapType::Satellite: return "Satellite (Esri)";
    case MapType::Automatic: return "Automatic";
  }
  return "Unknown";
}

Status status() {
  return currentStatus;
}

int lastError() {
  return currentError;
}

bool hasContours() {
  return rasterHasContours;
}

uint32_t revision() {
  return rasterRevision;
}

bool draw(Adafruit_ST7735& display, int16_t x, int16_t y,
          uint8_t magnification) {
  if (currentStatus != Status::Ready) return false;

  RenderTile tiles[MAX_RENDER_TILES];
  uint8_t tileCount;
  uint8_t zoom;
  portENTER_CRITICAL(&renderTilesMux);
  tileCount = renderTileCount;
  zoom = requestedZoom;
  memcpy(tiles, renderTiles, tileCount * sizeof(RenderTile));
  portEXIT_CRITICAL(&renderTilesMux);

  activeDisplay = &display;
  renderOriginX = x;
  renderOriginY = y;
  renderMagnification = magnification == 1 ? 1 : 2;
  const int32_t zoomTileCount = 1UL << zoom;
  bool complete = true;

  for (uint8_t index = 0; index < tileCount && complete; ++index) {
    const RenderTile& renderTile = tiles[index];
    const int32_t tileX = wrapTileX(renderTile.tileX, zoomTileCount);
    String path = tilePath(renderTile.layer, zoom, tileX,
                           static_cast<int32_t>(renderTile.tileY));
    if (!decodeTile(path, renderTile.tileX, renderTile.tileY, false)) {
      removeCacheFile(path);
      removeCacheFile(metaPath(path));
      complete = false;
      break;
    }
    if (renderTile.contours) {
      String contourPath = tilePath(TileLayer::Contours, zoom, tileX,
                                    static_cast<int32_t>(renderTile.tileY));
      if (!decodeTile(contourPath, renderTile.tileX, renderTile.tileY, true)) {
        removeCacheFile(contourPath);
        removeCacheFile(metaPath(contourPath));
      }
    }
  }

  activeDisplay = nullptr;
  if (!complete) {
    if (currentError != 12) currentError = 8;
    currentStatus = Status::Error;
  }
  return complete;
}

}  // namespace OsmMap
