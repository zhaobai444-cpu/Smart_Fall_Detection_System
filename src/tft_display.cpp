#include "tft_display.h"
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>
#include <Preferences.h>
#include <SPI.h>
#include <TJpg_Decoder.h>
#include <math.h>
#include <time.h>
#include "alarm_night_jpg.h"
#include "embedded_jpg_assets.h"
#include "language_glyphs.h"
#include "language_glyphs_extra.h"
#include "osm_map.h"

#ifndef OSM_MAP_ENABLED
#define OSM_MAP_ENABLED 0
#endif

namespace {
constexpr int SCREEN_W = 128;
constexpr int SCREEN_H = 160;
constexpr uint8_t WALK_FRAME_WIDTH = 48;
constexpr uint8_t WALK_FRAME_HEIGHT = 48;
constexpr uint8_t WALK_FRAME_COUNT = 28;
constexpr uint8_t GPS_POINTER_FRAME_WIDTH = 48;
constexpr uint8_t GPS_POINTER_FRAME_HEIGHT = 48;
constexpr uint8_t GPS_POINTER_FRAME_DELAY_MS = 42;
constexpr uint8_t GPS_POINTER_FRAME_COUNT = 28;
constexpr int8_t TFT_CS = 21;
constexpr int8_t TFT_DC = 22;
constexpr int8_t TFT_RST = 14;

constexpr uint16_t COLOR_BG = ST77XX_BLACK;
constexpr uint16_t COLOR_HEADER_BG = 0x10A2;
constexpr uint16_t COLOR_ACCENT = 0x05BF;
constexpr uint16_t COLOR_ORANGE = 0xFD20;
constexpr uint16_t COLOR_OK = 0x07E0;
constexpr uint16_t COLOR_WARN = 0xFFE0;
constexpr uint16_t COLOR_ERR = ST77XX_RED;

Adafruit_ST7735 *tftPtr = nullptr;
bool initialized = false;
unsigned long lastDrawMs = 0;
bool tftJpegClipEnabled = false;
int16_t tftJpegClipX = 0;
int16_t tftJpegClipY = 0;
int16_t tftJpegClipWidth = SCREEN_W;
int16_t tftJpegClipHeight = SCREEN_H;
#if OSM_MAP_ENABLED
unsigned long lastMapRetryMs = 0;
uint32_t lastDrawnMapRev = 0;
bool mapHasSeenGpsFix = false;
bool previousMapGpsFix = false;
bool refreshMapAfterGpsRecovery = false;
bool mapInitializationEnabled = true;
bool mapInitializationAttempted = false;
bool mapInitialized = false;
#endif
uint8_t lastMapLoadingContentState = 0xFF;
bool gpsHasEverFixed = false;
bool lastGpsDisconnectedState = false;
TftDisplay::DisplayScene lastScene = static_cast<TftDisplay::DisplayScene>(255);
bool lastAlarmState = false;
TftDisplay::WeatherPage lastTransitionWeatherPage =
    static_cast<TftDisplay::WeatherPage>(255);
uint8_t lastTransitionMenuSelection = 0xFF;
uint8_t lastTransitionMapSelection = 0xFF;
const char *lastTransitionTitle = "SMART FALL";
const char *transitionFromTitle = "SMART FALL";
const char *transitionToTitle = "SMART FALL";
unsigned long transitionStartedAt = 0;
bool transitionActive = false;
unsigned long menuBounceStartedAt = 0;
bool menuBounceActive = false;
TftDisplay::Language activeLanguage = TftDisplay::Language::TraditionalChinese;
uint8_t lastTransitionLanguageSelection = 0xFF;
uint8_t lastTransitionLanguageConfirmSelection = 0xFF;
uint8_t lastTransitionAlarmEditorPage = 0xFF;

bool tftJpegOutput(int16_t x, int16_t y, uint16_t width, uint16_t height,
                   uint16_t *bitmap) {
  if (bitmap == nullptr) return false;
  if (tftPtr == nullptr) return true;
  if (!tftJpegClipEnabled) {
    tftPtr->drawRGBBitmap(x, y, bitmap, width, height);
    return true;
  }

  int32_t left = x > tftJpegClipX ? x : tftJpegClipX;
  int32_t top = y > tftJpegClipY ? y : tftJpegClipY;
  int32_t right = x + width < tftJpegClipX + tftJpegClipWidth
                      ? x + width
                      : tftJpegClipX + tftJpegClipWidth;
  int32_t bottom = y + height < tftJpegClipY + tftJpegClipHeight
                       ? y + height
                       : tftJpegClipY + tftJpegClipHeight;
  if (left >= right || top >= bottom) return true;
  for (int32_t row = top; row < bottom; ++row) {
    const uint16_t *rowPixels =
        bitmap + (row - y) * width + (left - x);
    tftPtr->drawRGBBitmap(left, row, rowPixels, right - left, 1);
  }
  return true;
}

bool drawEmbeddedJpeg(const EmbeddedJpegAsset &image, int16_t x, int16_t y) {
  tftJpegClipEnabled = false;
  TJpgDec.setJpgScale(1);
  TJpgDec.setSwapBytes(false);
  TJpgDec.setCallback(tftJpegOutput);
  const JRESULT result =
      TJpgDec.drawJpg(x, y, image.data, static_cast<uint32_t>(image.size));
  if (result != JDR_OK) {
    Serial.printf("Flash JPG 解碼失敗 (result=%d)\n",
                  static_cast<int>(result));
    return false;
  }
  return true;
}

bool drawEmbeddedJpegRegion(const EmbeddedJpegAsset &image, int16_t x,
                            int16_t y, int16_t width, int16_t height) {
  tftJpegClipEnabled = true;
  tftJpegClipX = x;
  tftJpegClipY = y;
  tftJpegClipWidth = width;
  tftJpegClipHeight = height;
  TJpgDec.setJpgScale(1);
  TJpgDec.setSwapBytes(false);
  TJpgDec.setCallback(tftJpegOutput);
  const JRESULT result =
      TJpgDec.drawJpg(0, 0, image.data, static_cast<uint32_t>(image.size));
  tftJpegClipEnabled = false;
  if (result != JDR_OK) {
    Serial.printf("Flash JPG 區域解碼失敗 (result=%d)\n",
                  static_cast<int>(result));
    return false;
  }
  return true;
}

void restoreHomeBackgroundRegion(int x, int y, int width, int height) {
  drawEmbeddedJpegRegion(
      {WATCH_HOME_JPG, sizeof(WATCH_HOME_JPG)}, x, y, width, height);
}

uint32_t readUtf8Codepoint(const uint8_t *&cursor) {
  const uint8_t first = *cursor++;
  if (first < 0x80) return first;
  if ((first & 0xE0) == 0xC0) {
    return ((first & 0x1F) << 6) | (*cursor++ & 0x3F);
  }
  if ((first & 0xF0) == 0xE0) {
    return ((first & 0x0F) << 12) | ((*cursor++ & 0x3F) << 6) |
           (*cursor++ & 0x3F);
  }
  if ((first & 0xF8) == 0xF0) {
    return ((first & 0x07) << 18) | ((*cursor++ & 0x3F) << 12) |
           ((*cursor++ & 0x3F) << 6) | (*cursor++ & 0x3F);
  }
  return '?';
}

uint16_t multilingualTextWidth(const String &text, uint8_t textSize) {
  uint16_t width = 0;
  const uint8_t *cursor =
      reinterpret_cast<const uint8_t *>(text.c_str());
  while (*cursor) {
    const uint32_t codepoint = readUtf8Codepoint(cursor);
    width += static_cast<uint16_t>((codepoint < 0x80 ? 6 : 12) * textSize);
  }
  return width;
}

uint16_t renderedTextWidth(const String &text, uint8_t textSize) {
  if (activeLanguage != TftDisplay::Language::English) {
    return multilingualTextWidth(text, textSize);
  }
  tftPtr->setTextSize(textSize);
  int16_t x1, y1;
  uint16_t width, height;
  tftPtr->getTextBounds(text, 0, 0, &x1, &y1, &width, &height);
  return width;
}

String utf8PrefixWithinWidth(const String &text, uint16_t maxWidth) {
  const uint8_t *start =
      reinterpret_cast<const uint8_t *>(text.c_str());
  const uint8_t *cursor = start;
  uint16_t width = 0;
  while (*cursor) {
    const uint8_t *codepointStart = cursor;
    const uint32_t codepoint = readUtf8Codepoint(cursor);
    width += codepoint < 0x80 ? 6 : 12;
    if (width > maxWidth) {
      return text.substring(0, codepointStart - start);
    }
  }
  return text;
}

const LanguageGlyph *findGlyphInTable(const LanguageGlyph *glyphs,
                                      size_t glyphCount, uint32_t key) {
  size_t low = 0;
  size_t high = glyphCount;
  while (low < high) {
    const size_t middle = low + (high - low) / 2;
    const uint32_t candidate = pgm_read_dword(&glyphs[middle].key);
    if (candidate < key) {
      low = middle + 1;
    } else {
      high = middle;
    }
  }
  if (low >= glyphCount || pgm_read_dword(&glyphs[low].key) != key) {
    return nullptr;
  }
  return &glyphs[low];
}

const LanguageGlyph *findLanguageGlyph(uint32_t codepoint) {
  const uint32_t key =
      (static_cast<uint32_t>(activeLanguage) << 16) | codepoint;
  const LanguageGlyph *glyph =
      findGlyphInTable(LANGUAGE_GLYPHS, LANGUAGE_GLYPH_COUNT, key);
  return glyph != nullptr
             ? glyph
             : findGlyphInTable(EXTRA_LANGUAGE_GLYPHS,
                                EXTRA_LANGUAGE_GLYPH_COUNT, key);
}

void drawMultilingualText(const String &text, int16_t x, int16_t y,
                          uint16_t color, uint8_t textSize,
                          bool shadow = false) {
  const uint8_t *cursor =
      reinterpret_cast<const uint8_t *>(text.c_str());
  int16_t drawX = x;
  while (*cursor) {
    const uint32_t codepoint = readUtf8Codepoint(cursor);
    const uint8_t glyphScale = textSize;
    if (codepoint < 0x80) {
      const uint8_t character =
          static_cast<uint8_t>(codepoint ? codepoint : '?');
      const int16_t glyphY =
          y + static_cast<int16_t>((12 - 8) * glyphScale);
      if (shadow) {
        tftPtr->drawChar(drawX + 1, glyphY + 1, character, ST77XX_BLACK,
                         ST77XX_BLACK, glyphScale, glyphScale);
      }
      tftPtr->drawChar(drawX, glyphY, character, color, color, glyphScale,
                       glyphScale);
      drawX += 6 * glyphScale;
      continue;
    }

    const LanguageGlyph *glyph = findLanguageGlyph(codepoint);
    if (glyph == nullptr) {
      tftPtr->drawChar(drawX, y + 4 * glyphScale, '?', color, color,
                       glyphScale, glyphScale);
      drawX += 12 * glyphScale;
      continue;
    }
    const uint8_t *bitmap = glyph->bitmap;
    if (glyphScale == 1) {
      if (shadow) {
        tftPtr->drawBitmap(drawX + 1, y + 1, bitmap, 12, 12, ST77XX_BLACK);
      }
      tftPtr->drawBitmap(drawX, y, bitmap, 12, 12, color);
      drawX += 12;
      continue;
    }
    for (uint8_t row = 0; row < 12; ++row) {
      const uint8_t firstByte = pgm_read_byte(bitmap + row * 2);
      const uint8_t secondByte = pgm_read_byte(bitmap + row * 2 + 1);
      for (uint8_t column = 0; column < 12; ++column) {
        const uint8_t packedByte = column < 8 ? firstByte : secondByte;
        const uint8_t bit = column < 8 ? column : column - 8;
        if ((packedByte & (0x80 >> bit)) == 0) continue;
        if (shadow) {
          tftPtr->fillRect(drawX + column * glyphScale + 1,
                           y + row * glyphScale + 1, glyphScale, glyphScale,
                           ST77XX_BLACK);
        }
        tftPtr->fillRect(drawX + column * glyphScale,
                         y + row * glyphScale, glyphScale, glyphScale, color);
      }
    }
    drawX += 12 * glyphScale;
  }
}

void drawTextAt(const String &text, int16_t x, int16_t y, uint16_t color,
                uint16_t background, uint8_t textSize = 1) {
  if (activeLanguage == TftDisplay::Language::English) {
    tftPtr->setTextSize(textSize);
    tftPtr->setTextColor(color, background);
    tftPtr->setCursor(x, y);
    tftPtr->print(text);
    return;
  }
  const uint16_t width = multilingualTextWidth(text, textSize);
  tftPtr->fillRect(x, y, width, 12 * textSize, background);
  drawMultilingualText(text, x, y, color, textSize);
}

void drawCenteredText(const String &text, int y, uint8_t textSize = 1, uint16_t color = ST77XX_WHITE) {
  if (activeLanguage != TftDisplay::Language::English) {
    const int x = (SCREEN_W - multilingualTextWidth(text, textSize)) / 2;
    drawMultilingualText(text, x < 0 ? 0 : x, y, color, textSize);
    return;
  }
  tftPtr->setTextSize(textSize);
  tftPtr->setTextColor(color, COLOR_BG);
  int16_t x1, y1;
  uint16_t w, h;
  tftPtr->getTextBounds(text, 0, y, &x1, &y1, &w, &h);
  int x = (SCREEN_W - static_cast<int>(w)) / 2;
  if (x < 0) x = 0;
  tftPtr->setCursor(x, y);
  tftPtr->print(text);
}

void drawCenteredTextOnBackground(const String &text, int y,
                                  uint8_t textSize, uint16_t color,
                                  uint16_t background) {
  const uint16_t width = activeLanguage == TftDisplay::Language::English
                             ? text.length() * 6 * textSize
                             : multilingualTextWidth(text, textSize);
  const int16_t x = (SCREEN_W - width) / 2;
  if (activeLanguage == TftDisplay::Language::English) {
    tftPtr->setTextSize(textSize);
    tftPtr->setTextColor(color, background);
    tftPtr->setCursor(x < 0 ? 0 : x, y);
    tftPtr->print(text);
  } else {
    drawMultilingualText(text, x < 0 ? 0 : x, y, color, textSize);
  }
}

void drawCenteredTextInBox(const String &text, int16_t x, int16_t y,
                           int16_t width, int16_t height, uint16_t color,
                           uint16_t background) {
  const uint16_t textWidth = renderedTextWidth(text, 1);
  const int16_t textX =
      x + (width > textWidth ? (width - textWidth) / 2 : 0);
  const int16_t textHeight =
      activeLanguage == TftDisplay::Language::English ? 8 : 12;
  const int16_t textY =
      y + (height > textHeight ? (height - textHeight) / 2 : 0);
  if (activeLanguage == TftDisplay::Language::English) {
    tftPtr->setTextSize(1);
    tftPtr->setTextColor(color, background);
    tftPtr->setCursor(textX, textY);
    tftPtr->print(text);
  } else {
    drawMultilingualText(text, textX, textY, color, 1);
  }
}

void drawCenteredShadowText(const String &text, int y, uint8_t textSize,
                            uint16_t color) {
  if (activeLanguage != TftDisplay::Language::English) {
    const int x = (SCREEN_W - multilingualTextWidth(text, textSize)) / 2;
    drawMultilingualText(text, x < 0 ? 0 : x, y, color, textSize, true);
    return;
  }
  tftPtr->setTextSize(textSize);
  int16_t x1, y1;
  uint16_t w, h;
  tftPtr->getTextBounds(text, 0, y, &x1, &y1, &w, &h);
  int x = (SCREEN_W - static_cast<int>(w)) / 2;
  if (x < 0) x = 0;
  tftPtr->setTextColor(ST77XX_BLACK);
  tftPtr->setCursor(x + 1, y + 1);
  tftPtr->print(text);
  tftPtr->setTextColor(color);
  tftPtr->setCursor(x, y);
  tftPtr->print(text);
}

void drawOverlayText(const String &text, int16_t x, int16_t y,
                     uint16_t color, uint8_t textSize = 1) {
  if (activeLanguage != TftDisplay::Language::English) {
    drawMultilingualText(text, x, y, color, textSize, true);
    return;
  }
  tftPtr->setTextSize(textSize);
  tftPtr->setTextColor(ST77XX_BLACK);
  tftPtr->setCursor(x + 1, y + 1);
  tftPtr->print(text);
  tftPtr->setTextColor(color);
  tftPtr->setCursor(x, y);
  tftPtr->print(text);
}

void drawMenuCard(const String &label, int16_t y, bool selected) {
  constexpr int16_t CARD_X = 8;
  constexpr int16_t CARD_W = SCREEN_W - 16;
  constexpr int16_t CARD_H = 29;
  const uint16_t fillColor = selected ? 0x4208 : 0x2945;
  const uint16_t borderColor = selected ? 0xC618 : 0x7BEF;

  tftPtr->fillRoundRect(CARD_X, y, CARD_W, CARD_H, 5, fillColor);
  tftPtr->drawRoundRect(CARD_X, y, CARD_W, CARD_H, 5, borderColor);
  drawCenteredTextInBox(label, CARD_X + 13, y, CARD_W - 17, CARD_H,
                        ST77XX_WHITE, fillColor);
}

void drawWeatherMenuIcon(int16_t cx, int16_t cy) {
  tftPtr->fillCircle(cx + 6, cy - 5, 4, COLOR_WARN);
  tftPtr->drawLine(cx + 6, cy - 12, cx + 6, cy - 10, COLOR_WARN);
  tftPtr->drawLine(cx + 12, cy - 5, cx + 14, cy - 5, COLOR_WARN);
  tftPtr->drawLine(cx, cy - 5, cx - 2, cy - 5, COLOR_WARN);
  tftPtr->fillCircle(cx - 4, cy + 2, 5, COLOR_ACCENT);
  tftPtr->fillCircle(cx + 2, cy - 1, 6, COLOR_ACCENT);
  tftPtr->fillCircle(cx + 8, cy + 3, 4, COLOR_ACCENT);
  tftPtr->fillRoundRect(cx - 9, cy + 1, 19, 7, 3, COLOR_ACCENT);
}

void drawLanguageMenuIcon(int16_t cx, int16_t cy) {
  tftPtr->drawCircle(cx, cy, 10, COLOR_ACCENT);
  tftPtr->drawFastHLine(cx - 8, cy, 17, COLOR_ACCENT);
  tftPtr->drawFastHLine(cx - 6, cy - 5, 13, COLOR_ACCENT);
  tftPtr->drawFastHLine(cx - 6, cy + 5, 13, COLOR_ACCENT);
  tftPtr->drawLine(cx, cy - 9, cx, cy + 9, COLOR_ACCENT);
  tftPtr->drawLine(cx - 5, cy - 8, cx - 5, cy + 8, COLOR_ACCENT);
  tftPtr->drawLine(cx + 5, cy - 8, cx + 5, cy + 8, COLOR_ACCENT);
}

void drawAlarmMenuIcon(int16_t cx, int16_t cy) {
  tftPtr->drawCircle(cx, cy, 8, COLOR_WARN);
  tftPtr->drawLine(cx, cy, cx, cy - 5, COLOR_WARN);
  tftPtr->drawLine(cx, cy, cx + 4, cy + 2, COLOR_WARN);
  tftPtr->drawLine(cx - 6, cy - 8, cx - 9, cy - 12, COLOR_ACCENT);
  tftPtr->drawLine(cx + 6, cy - 8, cx + 9, cy - 12, COLOR_ACCENT);
  tftPtr->drawLine(cx - 5, cy + 8, cx - 8, cy + 11, COLOR_ACCENT);
  tftPtr->drawLine(cx + 5, cy + 8, cx + 8, cy + 11, COLOR_ACCENT);
}

void drawFunctionMenuTile(uint8_t index, int16_t x, int16_t y,
                          bool selected) {
  constexpr int16_t TILE_SIZE = 42;
  const uint16_t fillColor = selected ? 0x2104 : 0x1082;
  const uint16_t borderColor = selected ? COLOR_ACCENT : 0x4208;
  tftPtr->fillRoundRect(x, y, TILE_SIZE, TILE_SIZE, 7, fillColor);
  tftPtr->drawRoundRect(x, y, TILE_SIZE, TILE_SIZE, 7, borderColor);
  if (selected) {
    tftPtr->drawRoundRect(x + 2, y + 2, TILE_SIZE - 4, TILE_SIZE - 4, 5,
                          borderColor);
  }

  const int16_t cx = x + TILE_SIZE / 2;
  const int16_t cy = y + TILE_SIZE / 2;
  if (index == 0) {
    drawWeatherMenuIcon(cx, cy);
  } else if (index == 1) {
    drawLanguageMenuIcon(cx, cy);
  } else {
    drawAlarmMenuIcon(cx, cy);
  }
}

void drawBouncingSelection(int16_t rowY, int16_t x, int16_t width,
                           int16_t height, int16_t dotX,
                           unsigned long elapsed) {
  float spring = 0.0f;
  if (elapsed < TftDisplay::DISPLAY_TRANSITION_MS) {
    const float progress =
        static_cast<float>(elapsed) / TftDisplay::DISPLAY_TRANSITION_MS;
    spring = expf(-5.0f * progress) * cosf(progress * 14.0f);
  }

  const int16_t bounceY = static_cast<int16_t>(lroundf(4.0f * spring));
  const int16_t frameWidth =
      width - static_cast<int16_t>(lroundf(8.0f * spring));
  const int16_t frameHeight =
      height - static_cast<int16_t>(lroundf(4.0f * spring));
  const int16_t frameX = x + (width - frameWidth) / 2;
  const int16_t frameY =
      rowY + bounceY + (height - frameHeight) / 2;

  tftPtr->drawRoundRect(frameX, frameY, frameWidth, frameHeight, 5,
                        COLOR_ACCENT);
  tftPtr->fillCircle(dotX, rowY + 13 + bounceY, 3, COLOR_ACCENT);
}

void drawHeader(const TftDisplay::FrameState &state) {
  tftPtr->fillRect(0, 0, SCREEN_W, 14, COLOR_HEADER_BG);
  tftPtr->setTextSize(1);
  tftPtr->setTextColor(ST77XX_WHITE, COLOR_HEADER_BG);
  tftPtr->setCursor(2, 3);

  struct tm timeinfo;
  if ((state.timeSynchronized || state.alarmTimeAvailable) &&
      getLocalTime(&timeinfo, 0)) {
    char buf[16];
    snprintf(buf, sizeof(buf), "%02d:%02d:%02d", timeinfo.tm_hour, timeinfo.tm_min, timeinfo.tm_sec);
    tftPtr->print(buf);
  } else {
    tftPtr->print("--:--:--");
  }

  tftPtr->setCursor(62, 3);
  tftPtr->setTextColor(state.wifiConnected ? COLOR_OK : COLOR_WARN, COLOR_HEADER_BG);
  tftPtr->print(state.wifiConnected ? "W:OK" : "W:--");

  tftPtr->setCursor(96, 3);
  tftPtr->setTextColor(state.gpsFix ? COLOR_OK : COLOR_WARN, COLOR_HEADER_BG);
  tftPtr->print(state.gpsFix ? "GPS*" : "GPS?");
}

void drawWifiWaveIcon(int16_t cx, int16_t cy, uint8_t activeWave, uint16_t activeColor) {
  tftPtr->fillCircle(cx, cy, 3, activeColor);
  for (uint8_t wave = 1; wave <= 3; ++wave) {
    const int16_t r = wave * 7;
    const uint16_t color = (wave <= activeWave) ? activeColor : 0x2945;
    for (int16_t deg = -45; deg <= 45; deg += 3) {
      const float rad = deg * 0.01745329f;
      const int16_t px = cx + static_cast<int16_t>(lroundf(sinf(rad) * r));
      const int16_t py = cy - static_cast<int16_t>(lroundf(cosf(rad) * r));
      tftPtr->drawPixel(px, py, color);
      tftPtr->drawPixel(px, py - 1, color);
    }
  }
}

void drawMapLoading(const TftDisplay::FrameState &state, bool fullClear) {
  if (fullClear) tftPtr->fillScreen(COLOR_BG);
  drawHeader(state);

  const uint8_t contentState =
      !state.gpsFix ? 0
      : !state.wifiConfigured ? 1
      : state.wifiConnectionLost && !state.wifiConnected ? 2
      : !state.wifiConnected ? 3
      : 4;
  if (fullClear || contentState != lastMapLoadingContentState) {
    tftPtr->fillRect(0, 32, SCREEN_W, 118, COLOR_BG);
    lastMapLoadingContentState = contentState;
  }

  const uint8_t phase = (millis() / 300) % 4;
  if (!state.gpsFix) {
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::PleaseFixGps),
                     75, 1, COLOR_WARN);
  } else if (!state.wifiConfigured) {
    drawWifiWaveIcon(SCREEN_W / 2, 62, 0, COLOR_WARN);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::WifiNotConfigured),
                     82, 1, COLOR_WARN);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::CheckWifiSettings),
                     100, 1, 0xBDF7);
  } else if (state.wifiConnectionLost && !state.wifiConnected) {
    drawWifiWaveIcon(SCREEN_W / 2, 62, phase, COLOR_WARN);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::WifiDisconnected),
                     82, 1, COLOR_WARN);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::Reconnecting),
                     100, 1, 0xBDF7);
  } else if (!state.wifiConnected) {
    drawWifiWaveIcon(SCREEN_W / 2, 62, phase, COLOR_ACCENT);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::ConnectingWifi),
                     82, 1, COLOR_ACCENT);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::MapWaitsWifi),
                     100, 1, 0xBDF7);
  } else {
    drawWifiWaveIcon(SCREEN_W / 2, 62, 3, COLOR_OK);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::WifiConnected),
                     82, 1, COLOR_OK);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::PreparingMap),
                     100, 1, COLOR_ACCENT);
  }
}

void drawGpsDisconnected(const TftDisplay::FrameState &state, bool fullClear) {
  if (fullClear) tftPtr->fillScreen(COLOR_BG);
  drawHeader(state);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::GpsDisconnected),
                   58, 1, COLOR_WARN);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::PleaseFixGps),
                   78, 1, COLOR_WARN);
}

void drawWalkSplash(unsigned long elapsed, bool fullClear) {
  if (fullClear) tftPtr->fillScreen(COLOR_BG);
  const uint8_t frameIdx = (elapsed / 90) % WALK_FRAME_COUNT;
  constexpr int charX = (SCREEN_W - WALK_FRAME_WIDTH) / 2;

  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::SplashName),
                   16, 1, COLOR_ORANGE);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::SplashSystem),
                   30, 1, COLOR_ACCENT);
  drawEmbeddedJpeg(WALK_FRAMES[frameIdx], charX, 54);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::Initializing),
                   122, 1, 0xBDF7);
}

void drawGpsSearching(unsigned long searchElapsed, const TftDisplay::FrameState &state, bool fullClear) {
  if (fullClear) tftPtr->fillScreen(COLOR_BG);
  drawHeader(state);

  constexpr int iconX = (SCREEN_W - GPS_POINTER_FRAME_WIDTH) / 2;
  const uint8_t frameIdx = (millis() / GPS_POINTER_FRAME_DELAY_MS) % GPS_POINTER_FRAME_COUNT;
  drawEmbeddedJpeg(GPS_FRAMES[frameIdx], iconX, 24);

  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::GpsSearching),
                   86, 1, ST77XX_WHITE);
  const unsigned long elapsedSeconds = searchElapsed / 1000;
  String timeLabel =
      String(TftDisplay::text(activeLanguage, TftDisplay::TextId::Time)) +
      ": ";
  if (elapsedSeconds >= 60) {
    timeLabel += String(elapsedSeconds / 60) + " " +
        TftDisplay::text(activeLanguage, TftDisplay::TextId::Minutes) + " " +
        String(elapsedSeconds % 60) + " ";
  } else {
    timeLabel += String(elapsedSeconds) + " ";
  }
  timeLabel += TftDisplay::text(activeLanguage, TftDisplay::TextId::Seconds);
  drawCenteredText(timeLabel, 104, 1, 0xBDF7);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::MoveOutdoors),
                   132, 1, 0x7BEF);
}

void drawGpsFixProgress(unsigned long sceneElapsed, const TftDisplay::FrameState &state, bool fullClear) {
  if (fullClear) tftPtr->fillScreen(COLOR_BG);
  drawHeader(state);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::GpsLocked),
                   42, 1, COLOR_OK);

  float progress = static_cast<float>(sceneElapsed) / TftDisplay::GPS_FIX_PROGRESS_MS;
  if (progress > 1.0f) progress = 1.0f;

  constexpr int barX = 14;
  constexpr int barY = 72;
  constexpr int barW = 100;
  constexpr int barH = 14;
  tftPtr->drawRect(barX, barY, barW, barH, ST77XX_WHITE);
  tftPtr->fillRect(barX + 2, barY + 2, static_cast<int>((barW - 4) * progress), barH - 4, COLOR_OK);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::PreparingWifi),
                   102, 1, 0xBDF7);
}

void drawWatchHome(const TftDisplay::FrameState &state, bool fullClear) {
  struct tm timeinfo;
  const bool hasTime = state.timeSynchronized && getLocalTime(&timeinfo, 0);
  const int second = hasTime ? timeinfo.tm_sec : (millis() / 1000) % 60;
  static int lastSecond = -1;
  static bool lastWifiConnected = false;
  static bool lastTimeAvailable = false;
  const bool timeAvailabilityChanged = hasTime != lastTimeAvailable;
  if (!fullClear && second == lastSecond &&
      state.wifiConnected == lastWifiConnected &&
      !timeAvailabilityChanged) {
    return;
  }
  lastSecond = second;
  lastWifiConnected = state.wifiConnected;
  lastTimeAvailable = hasTime;

  if (fullClear || timeAvailabilityChanged) {
    drawEmbeddedJpeg({WATCH_HOME_JPG, sizeof(WATCH_HOME_JPG)}, 0, 0);
  } else {
    restoreHomeBackgroundRegion(16, 40, 96, 24);
    restoreHomeBackgroundRegion(48, 72, 32, 10);
    restoreHomeBackgroundRegion(30, 90, 68, 10);
  }
  drawCenteredShadowText(TftDisplay::text(activeLanguage,
                                           TftDisplay::TextId::WatchHome),
                         8, 1, ST77XX_WHITE);
  if (hasTime) {
    char timeText[6];
    char secondsText[4];
    char dateText[16];
    snprintf(timeText, sizeof(timeText), "%02d:%02d",
             timeinfo.tm_hour, timeinfo.tm_min);
    snprintf(secondsText, sizeof(secondsText), ":%02d", timeinfo.tm_sec);
    strftime(dateText, sizeof(dateText), "%Y/%m/%d", &timeinfo);
    drawCenteredShadowText(timeText, 42, 3, COLOR_ACCENT);
    drawCenteredShadowText(secondsText, 74, 1, 0xBDF7);
    drawCenteredShadowText(dateText, 92, 1, ST77XX_WHITE);
  } else {
    drawCenteredShadowText("--:--", 42, 3, 0xBDF7);
  }
}

void drawFunctionMenu(const TftDisplay::FrameState &state, bool fullClear) {
  static uint8_t lastSelection = 0xFF;
  const bool redraw = fullClear || state.menuSelection != lastSelection;
  if (!redraw) return;
  lastSelection = state.menuSelection;
  constexpr int16_t TILE_X[] = {15, 71, 43};
  constexpr int16_t TILE_Y[] = {34, 34, 88};

  tftPtr->fillScreen(COLOR_BG);
  tftPtr->fillRect(0, 0, SCREEN_W, 20, COLOR_HEADER_BG);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::FunctionMenu),
                   6, 1, ST77XX_WHITE);

  for (uint8_t index = 0; index < 3; ++index) {
    drawFunctionMenuTile(index, TILE_X[index], TILE_Y[index],
                         index == state.menuSelection);
  }
}

uint16_t interpolateColor(uint16_t from, uint16_t to, float amount) {
  const uint8_t fromRed = (from >> 11) & 0x1F;
  const uint8_t fromGreen = (from >> 5) & 0x3F;
  const uint8_t fromBlue = from & 0x1F;
  const uint8_t toRed = (to >> 11) & 0x1F;
  const uint8_t toGreen = (to >> 5) & 0x3F;
  const uint8_t toBlue = to & 0x1F;
  const uint8_t red = static_cast<uint8_t>(
      fromRed + (toRed - fromRed) * amount);
  const uint8_t green = static_cast<uint8_t>(
      fromGreen + (toGreen - fromGreen) * amount);
  const uint8_t blue = static_cast<uint8_t>(
      fromBlue + (toBlue - fromBlue) * amount);
  return static_cast<uint16_t>((red << 11) | (green << 5) | blue);
}

void drawAlarmDialog(const TftDisplay::FrameState &state) {
  if (state.alarmDialog == TftDisplay::AlarmDialog::None) return;

  constexpr float ANIMATION_MS = 220.0f;
  constexpr int16_t DIALOG_HEIGHT = 84;
  const float time = state.alarmDialogElapsedMs >= ANIMATION_MS
                         ? 1.0f
                         : state.alarmDialogElapsedMs / ANIMATION_MS;
  const float easeOut = 1.0f - powf(1.0f - time, 3.0f);
  const float visible = state.alarmDialogClosing ? 1.0f : easeOut;
  const int16_t height = static_cast<int16_t>(DIALOG_HEIGHT * visible);
  if (height < 2) return;

  const int16_t y = 80 - height / 2;
  tftPtr->fillRoundRect(5, y, SCREEN_W - 10, height, 8, 0x0841);
  tftPtr->drawRoundRect(5, y, SCREEN_W - 10, height, 8,
                        state.alarmDialog == TftDisplay::AlarmDialog::RingingAction
                            ? COLOR_ORANGE
                            : COLOR_ACCENT);

  if (height >= 28) {
    const TftDisplay::TextId titleId =
        state.alarmDialog == TftDisplay::AlarmDialog::RingingAction
            ? TftDisplay::TextId::AlarmRinging
            : TftDisplay::TextId::AlarmDeleteConfirm;
    drawCenteredText(TftDisplay::text(activeLanguage, titleId), y + 8, 1,
                     ST77XX_WHITE);
  }
  if (height >= 68) {
    const TftDisplay::TextId firstChoiceId =
        state.alarmDialog == TftDisplay::AlarmDialog::RingingAction
            ? TftDisplay::TextId::AlarmSnooze
            : TftDisplay::TextId::AlarmDelete;
    const TftDisplay::TextId secondChoiceId =
        state.alarmDialog == TftDisplay::AlarmDialog::RingingAction
            ? TftDisplay::TextId::AlarmDismiss
            : TftDisplay::TextId::Cancel;
    const TftDisplay::TextId choiceIds[] = {firstChoiceId, secondChoiceId};
    for (uint8_t index = 0; index < 2; ++index) {
      const int16_t optionY = y + 29 + index * 20;
      const bool selected = index == state.alarmDialogSelection;
      const uint16_t fill = selected ? 0x2945 : 0x10A2;
      tftPtr->fillRoundRect(15, optionY, SCREEN_W - 30, 17, 4, fill);
      tftPtr->drawRoundRect(
          15, optionY, SCREEN_W - 30, 17, 4,
          selected ? COLOR_ACCENT : 0x4208);
      drawCenteredTextInBox(
          TftDisplay::text(activeLanguage, choiceIds[index]), 16, optionY,
          SCREEN_W - 32, 17, selected ? ST77XX_WHITE : 0xBDF7, fill);
    }
  }
  if (height >= 82) {
    drawCenteredText(
        TftDisplay::text(activeLanguage, TftDisplay::TextId::AlarmConfirmHint),
        y + 70, 1, 0xBDF7);
  }
}

void drawAlarmClock(const TftDisplay::FrameState &state, bool fullClear) {
  if (!fullClear && state.alarmDialog != TftDisplay::AlarmDialog::None) {
    drawAlarmDialog(state);
    return;
  }

  static uint8_t lastSelection = 0xFF;
  static bool toggleInitialized = false;
  static bool lastEnabled[TftDisplay::ALARM_COUNT] = {};
  static bool toggleFromEnabled[TftDisplay::ALARM_COUNT] = {};
  static unsigned long toggleStartedAt[TftDisplay::ALARM_COUNT] = {};
  constexpr int16_t ROW_Y = 32;
  constexpr int16_t ROW_HEIGHT = 18;
  const unsigned long now = millis();
  if (!toggleInitialized) {
    for (uint8_t index = 0; index < TftDisplay::ALARM_COUNT; ++index) {
      lastEnabled[index] = state.alarms[index].enabled;
      toggleFromEnabled[index] = lastEnabled[index];
      toggleStartedAt[index] = now;
    }
    toggleInitialized = true;
  }
  if (fullClear) {
    drawEmbeddedJpeg({ALARM_NIGHT_JPG, sizeof(ALARM_NIGHT_JPG)}, 0, 0);
    lastSelection = state.alarmSelection;
  } else if (lastSelection != state.alarmSelection) {
    const int16_t previousRowY = ROW_Y + lastSelection * ROW_HEIGHT;
    drawEmbeddedJpegRegion({ALARM_NIGHT_JPG, sizeof(ALARM_NIGHT_JPG)}, 0,
                           previousRowY, SCREEN_W, ROW_HEIGHT);
    lastSelection = state.alarmSelection;
  }
  drawHeader(state);

  const bool pulse = ((millis() / 500) % 2) == 0;
  const uint16_t frameColor =
      state.alarmRinging ? (pulse ? COLOR_ERR : COLOR_ORANGE) : COLOR_ACCENT;
  drawCenteredShadowText(
      TftDisplay::text(activeLanguage, TftDisplay::TextId::AlarmClock), 19, 1,
      ST77XX_WHITE);

  for (uint8_t index = 0; index < TftDisplay::ALARM_COUNT; ++index) {
    const TftDisplay::AlarmSchedule &alarm = state.alarms[index];
    const int16_t y = ROW_Y + index * ROW_HEIGHT;
    const bool selected = index == state.alarmSelection;
    const uint16_t rowColor = selected ? 0x2945 : COLOR_BG;
    if (alarm.enabled != lastEnabled[index]) {
      toggleFromEnabled[index] = lastEnabled[index];
      lastEnabled[index] = alarm.enabled;
      toggleStartedAt[index] = now;
    }
    if (selected) {
      tftPtr->fillRoundRect(3, y, SCREEN_W - 6, ROW_HEIGHT - 1, 3,
                            rowColor);
    }
    if (alarm.configured) {
      char timeText[9];
      char dateText[11];
      snprintf(timeText, sizeof(timeText), "%02u:%02u:%02u",
               static_cast<unsigned>(alarm.hour),
               static_cast<unsigned>(alarm.minute),
               static_cast<unsigned>(alarm.second));
      snprintf(dateText, sizeof(dateText), "%04u/%02u/%02u",
               static_cast<unsigned>(alarm.year),
               static_cast<unsigned>(alarm.month),
               static_cast<unsigned>(alarm.day));
      const uint16_t textColor =
          selected ? ST77XX_WHITE : (alarm.enabled ? 0xBDF7 : 0x7BEF);
      drawOverlayText(timeText, 8, y, textColor);
      drawOverlayText(dateText, 8, y + 9, 0xBDF7);

      const float progress =
          min(1.0f, (now - toggleStartedAt[index]) / 220.0f);
      const float eased = 1.0f - powf(1.0f - progress, 3.0f);
      const int16_t fromX = toggleFromEnabled[index] ? 114 : 103;
      const int16_t toX = alarm.enabled ? 114 : 103;
      const int16_t knobX =
          fromX + static_cast<int16_t>((toX - fromX) * eased);
      const uint16_t fromTrack =
          toggleFromEnabled[index] ? COLOR_ACCENT : 0x528A;
      const uint16_t toTrack = alarm.enabled ? COLOR_ACCENT : 0x528A;
      const uint16_t trackColor = interpolateColor(fromTrack, toTrack, eased);
      const uint16_t fromKnob =
          toggleFromEnabled[index] ? ST77XX_WHITE : 0xBDF7;
      const uint16_t toKnob = alarm.enabled ? ST77XX_WHITE : 0xBDF7;
      const uint16_t knobColor = interpolateColor(fromKnob, toKnob, eased);
      tftPtr->fillRoundRect(96, y + 3, 26, 13, 7, trackColor);
      tftPtr->fillCircle(knobX, y + 9, 5, knobColor);
      if (state.alarmRinging && selected) {
        tftPtr->drawRoundRect(91, y + 1, 33, 16, 5, frameColor);
      }
    } else {
      drawOverlayText(TftDisplay::text(activeLanguage,
                                       TftDisplay::TextId::AlarmAdd),
                      8, y + 5, selected ? ST77XX_WHITE : 0xBDF7);
    }
    tftPtr->drawFastHLine(7, y + ROW_HEIGHT - 1, SCREEN_W - 14, 0x4208);
    if (selected) {
      tftPtr->drawRoundRect(3, y, SCREEN_W - 6, ROW_HEIGHT - 1, 3,
                            frameColor);
    }
  }

  tftPtr->fillRect(0, 144, SCREEN_W, SCREEN_H - 144, COLOR_BG);
  const TftDisplay::TextId hintId =
      state.alarmEditInvalid
          ? (state.alarmTimeAvailable ? TftDisplay::TextId::AlarmMustFuture
                                      : TftDisplay::TextId::AlarmNeedSync)
          : TftDisplay::TextId::AlarmHint;
  drawCenteredText(TftDisplay::text(activeLanguage, hintId), 143, 1,
                   state.alarmEditInvalid ? COLOR_WARN : ST77XX_WHITE);
  if (!state.alarmEditInvalid) {
    drawCenteredText(
        TftDisplay::text(activeLanguage, TftDisplay::TextId::AlarmDeleteHint),
        153, 1, 0xBDF7);
  }
  drawAlarmDialog(state);
}

void drawAlarmEditorField(const String &value, int16_t x, int16_t y,
                          int16_t width, bool selected, bool pulse) {
  const uint16_t fillColor = selected ? 0x2945 : 0x10A2;
  tftPtr->fillRoundRect(x, y, width, 27, 4, fillColor);
  tftPtr->drawRoundRect(x, y, width, 27, 4,
                        selected ? (pulse ? COLOR_ACCENT : 0xBDF7) : 0x4208);
  const int16_t textWidth = value.length() * 12;
  tftPtr->setTextSize(2);
  tftPtr->setTextColor(selected ? ST77XX_WHITE : 0xBDF7, fillColor);
  tftPtr->setCursor(x + (width - textWidth) / 2, y + 7);
  tftPtr->print(value);
}

void drawAlarmEditor(const TftDisplay::FrameState &state, bool fullClear) {
  if (fullClear) {
    drawEmbeddedJpeg({ALARM_NIGHT_JPG, sizeof(ALARM_NIGHT_JPG)}, 0, 0);
  }
  drawHeader(state);
  const bool editingDate = state.alarmEditField < 3;
  const uint16_t activeColor =
      ((millis() / 350) % 2) == 0 ? COLOR_ACCENT : 0xBDF7;
  const TftDisplay::TextId fieldNameIds[] = {
      TftDisplay::TextId::AlarmFieldYear,
      TftDisplay::TextId::AlarmFieldMonth,
      TftDisplay::TextId::AlarmFieldDay,
      TftDisplay::TextId::AlarmFieldHour,
      TftDisplay::TextId::AlarmFieldMinute,
      TftDisplay::TextId::AlarmFieldSecond};
  const String editorTitle =
      String(TftDisplay::text(
          activeLanguage, editingDate ? TftDisplay::TextId::AlarmEditorDate
                                      : TftDisplay::TextId::AlarmEditorTime)) +
      " " +
      TftDisplay::text(activeLanguage,
                       fieldNameIds[state.alarmEditField < 6
                                        ? state.alarmEditField
                                        : 5]);
  tftPtr->fillRoundRect(8, 18, SCREEN_W - 16, 19, 5, COLOR_HEADER_BG);
  tftPtr->drawRoundRect(8, 18, SCREEN_W - 16, 19, 5, activeColor);
  drawCenteredTextInBox(editorTitle, 10, 18, SCREEN_W - 20, 19,
                        ST77XX_WHITE, COLOR_HEADER_BG);

  const TftDisplay::AlarmSchedule &alarm = state.alarmDraft;
  char year[5];
  char month[3];
  char day[3];
  char hour[3];
  char minute[3];
  char second[3];
  snprintf(year, sizeof(year), "%04u", static_cast<unsigned>(alarm.year));
  snprintf(month, sizeof(month), "%02u", static_cast<unsigned>(alarm.month));
  snprintf(day, sizeof(day), "%02u", static_cast<unsigned>(alarm.day));
  snprintf(hour, sizeof(hour), "%02u", static_cast<unsigned>(alarm.hour));
  snprintf(minute, sizeof(minute), "%02u",
           static_cast<unsigned>(alarm.minute));
  snprintf(second, sizeof(second), "%02u",
           static_cast<unsigned>(alarm.second));

  drawCenteredShadowText(
      TftDisplay::text(activeLanguage, TftDisplay::TextId::AlarmEditorDate),
      40, 1, editingDate ? ST77XX_WHITE : 0xBDF7);
  drawAlarmEditorField(year, 3, 49, 49, state.alarmEditField == 0,
                       activeColor == COLOR_ACCENT);
  drawAlarmEditorField(month, 60, 49, 27, state.alarmEditField == 1,
                       activeColor == COLOR_ACCENT);
  drawAlarmEditorField(day, 95, 49, 27, state.alarmEditField == 2,
                       activeColor == COLOR_ACCENT);
  tftPtr->setTextSize(2);
  tftPtr->setTextColor(ST77XX_WHITE);
  tftPtr->setCursor(53, 56);
  tftPtr->print('/');
  tftPtr->setCursor(88, 56);
  tftPtr->print('/');

  drawCenteredShadowText(
      TftDisplay::text(activeLanguage, TftDisplay::TextId::AlarmEditorTime),
      84, 1, editingDate ? 0xBDF7 : ST77XX_WHITE);
  drawAlarmEditorField(hour, 13, 93, 27, state.alarmEditField == 3,
                       activeColor == COLOR_ACCENT);
  drawAlarmEditorField(minute, 50, 93, 27, state.alarmEditField == 4,
                       activeColor == COLOR_ACCENT);
  drawAlarmEditorField(second, 87, 93, 27, state.alarmEditField == 5,
                       activeColor == COLOR_ACCENT);
  tftPtr->setTextSize(2);
  tftPtr->setTextColor(ST77XX_WHITE);
  tftPtr->setCursor(42, 100);
  tftPtr->print(':');
  tftPtr->setCursor(79, 100);
  tftPtr->print(':');

  for (uint8_t field = 0; field < 6; ++field) {
    tftPtr->fillCircle(29 + field * 14, 131, 2,
                       field == state.alarmEditField ? activeColor : 0x7BEF);
  }
  const TftDisplay::TextId hintId =
      state.alarmEditInvalid
          ? (state.alarmTimeAvailable
                 ? TftDisplay::TextId::AlarmMustFuture
                 : TftDisplay::TextId::AlarmNeedSync)
          : state.alarmEditField == 5
                ? TftDisplay::TextId::AlarmEditorSaveHint
                : TftDisplay::TextId::AlarmEditorHint;
  drawCenteredText(TftDisplay::text(activeLanguage, hintId), 145, 1,
                   state.alarmEditInvalid ? COLOR_WARN : ST77XX_WHITE);
  drawCenteredText(
      TftDisplay::text(activeLanguage, TftDisplay::TextId::AlarmCancelHint),
      155, 1, 0xBDF7);
}

void drawLanguageBackground() {
  drawEmbeddedJpeg({LANGUAGE_JPG, sizeof(LANGUAGE_JPG)}, 0, 0);
}

void restoreLanguageBackgroundRegion(int x, int y, int width, int height) {
  drawEmbeddedJpegRegion({LANGUAGE_JPG, sizeof(LANGUAGE_JPG)}, x, y, width,
                         height);
}

void drawLanguageOption(uint8_t index, uint8_t selectedIndex,
                        bool drawSelection) {
  const TftDisplay::Language option =
      static_cast<TftDisplay::Language>(index);
  const String label(TftDisplay::languageOptionName(option, activeLanguage));
  const int16_t rowY = 30 + index * 23;
  const bool selected = index == selectedIndex;
  tftPtr->fillRoundRect(9, rowY, SCREEN_W - 18, 21, 5,
                        selected ? 0x10A2 : 0x0008);
  drawCenteredShadowText(label, rowY + 6, 1,
                         selected ? ST77XX_WHITE : 0xBDF7);
  if (selected && drawSelection) {
    const unsigned long elapsed = millis() - menuBounceStartedAt;
    drawBouncingSelection(rowY - 1, 7, SCREEN_W - 14, 23, 18, elapsed);
  }
}

void drawLanguageMenu(const TftDisplay::FrameState &state, bool fullClear) {
  static uint8_t lastSelection = 0xFF;
  const bool selectionChanged = state.languageSelection != lastSelection;
  if (!fullClear && !selectionChanged && !menuBounceActive) return;

  if (fullClear) {
    drawLanguageBackground();
    drawCenteredShadowText(TftDisplay::text(activeLanguage,
                                             TftDisplay::TextId::Language),
                           7, 1, ST77XX_WHITE);
    for (uint8_t index = 0; index < TftDisplay::LANGUAGE_COUNT; ++index) {
      drawLanguageOption(index, state.languageSelection,
                         index == state.languageSelection);
    }
  } else {
    if (selectionChanged && lastSelection < TftDisplay::LANGUAGE_COUNT) {
      const int16_t oldY = 30 + lastSelection * 23;
      restoreLanguageBackgroundRegion(0, oldY - 1, SCREEN_W, 24);
      drawLanguageOption(lastSelection, state.languageSelection, false);
    }
    if (selectionChanged || menuBounceActive) {
      const int16_t selectedY = 30 + state.languageSelection * 23;
      restoreLanguageBackgroundRegion(0, selectedY - 1, SCREEN_W, 24);
      drawLanguageOption(state.languageSelection, state.languageSelection,
                         true);
    }
  }

  if (menuBounceActive &&
      millis() - menuBounceStartedAt >= TftDisplay::DISPLAY_TRANSITION_MS) {
    menuBounceActive = false;
  }
  lastSelection = state.languageSelection;
}

void drawLanguageConfirmation(const TftDisplay::FrameState &state,
                              bool fullClear) {
  static uint8_t lastSelection = 0xFF;
  const bool selectionChanged =
      state.languageConfirmSelection != lastSelection;
  if (!fullClear && !selectionChanged && !menuBounceActive) return;

  if (fullClear) {
    drawLanguageBackground();
    drawCenteredShadowText(TftDisplay::text(activeLanguage,
                                             TftDisplay::TextId::ConfirmSwitch),
                           19, 1, ST77XX_WHITE);
    const TftDisplay::Language choice =
        static_cast<TftDisplay::Language>(state.languageSelection %
                                          TftDisplay::LANGUAGE_COUNT);
    tftPtr->fillRoundRect(10, 49, SCREEN_W - 20, 32, 7, 0x10A2);
    drawCenteredShadowText(
        TftDisplay::languageOptionName(choice, activeLanguage), 59, 1,
        COLOR_ACCENT);
  } else {
    restoreLanguageBackgroundRegion(0, 100, SCREEN_W, 36);
  }

  const char *choices[] = {
      TftDisplay::text(activeLanguage, TftDisplay::TextId::Yes),
      TftDisplay::text(activeLanguage, TftDisplay::TextId::No)};
  for (uint8_t index = 0; index < 2; ++index) {
    const int16_t x = 12 + index * 54;
    const bool selected = index == state.languageConfirmSelection;
    tftPtr->fillRoundRect(x, 105, 50, 29, 6,
                          selected ? 0x10A2 : 0x0008);
    drawCenteredTextInBox(choices[index], x, 105, 50, 29,
                          selected ? ST77XX_WHITE : 0xBDF7,
                          selected ? 0x10A2 : 0x0008);
    if (selected) {
      const unsigned long elapsed = millis() - menuBounceStartedAt;
      drawBouncingSelection(107, x - 1, 52, 25, x + 7, elapsed);
    }
  }

  if (menuBounceActive &&
      millis() - menuBounceStartedAt >= TftDisplay::DISPLAY_TRANSITION_MS) {
    menuBounceActive = false;
  }
  lastSelection = state.languageConfirmSelection;
}

const char *weatherConditionLabel(int code) {
  switch (code) {
    case 0:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::CondSun);
    case 1:
      return TftDisplay::text(activeLanguage,
                              TftDisplay::TextId::CondMainlyClear);
    case 2:
      return TftDisplay::text(activeLanguage,
                              TftDisplay::TextId::CondPartlyCloudy);
    case 3:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::CondCloudy);
    case 45:
    case 48:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::CondFog);
    case 51:
    case 53:
    case 55:
    case 56:
    case 57:
    case 61:
    case 63:
    case 65:
    case 66:
    case 67:
    case 80:
    case 81:
    case 82:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::CondRain);
    case 71:
    case 73:
    case 75:
    case 77:
    case 85:
    case 86:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::CondSnow);
    case 95:
    case 96:
    case 99:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::CondStorm);
    default:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::CondUnknown);
  }
}

const char *windDirectionLabel(float degrees) {
  constexpr const char *DIRECTIONS[] = {"N", "E", "S", "W"};
  const int index = static_cast<int>(lroundf(degrees / 90.0f)) % 4;
  return DIRECTIONS[index];
}

const char *uvIndexLabel(float uvIndex) {
  if (uvIndex < 3.0f) return "L";
  if (uvIndex < 6.0f) return "M";
  if (uvIndex < 8.0f) return "H";
  if (uvIndex < 11.0f) return "VH";
  return "X";
}

void drawWeatherBackdrop() {
  constexpr uint16_t SKY = 0x0864;
  tftPtr->fillScreen(SKY);
  for (int16_t i = 0; i < 12; ++i) {
    const int16_t x = 7 + (i * 37) % (SCREEN_W - 14);
    const int16_t y = 24 + (i * 19) % 46;
    tftPtr->drawPixel(x, y, (i % 3) == 0 ? 0x5D7F : 0x2B4D);
  }
  tftPtr->drawRoundRect(2, 16, SCREEN_W - 4, SCREEN_H - 19, 8, 0x2B4D);
}

enum class WeatherSymbol : uint8_t {
  Clear,
  PartlyCloudy,
  Cloudy,
  Fog,
  Rain,
  Snow,
  Thunderstorm,
  Unknown
};

WeatherSymbol weatherSymbolForCode(int code) {
  if (code == 0) return WeatherSymbol::Clear;
  if (code == 1 || code == 2) return WeatherSymbol::PartlyCloudy;
  if (code == 3) return WeatherSymbol::Cloudy;
  if (code == 45 || code == 48) return WeatherSymbol::Fog;
  if ((code >= 51 && code <= 67) || (code >= 80 && code <= 82)) {
    return WeatherSymbol::Rain;
  }
  if ((code >= 71 && code <= 77) || code == 85 || code == 86) {
    return WeatherSymbol::Snow;
  }
  if (code == 95 || code == 96 || code == 99) {
    return WeatherSymbol::Thunderstorm;
  }
  return WeatherSymbol::Unknown;
}

void drawWeatherSymbol(int weatherCode, int16_t cx, int16_t cy,
                       int16_t unit, bool animate,
                       bool showPrecipitation = true) {
  const WeatherSymbol symbol = weatherSymbolForCode(weatherCode);
  const uint16_t cloudColor =
      symbol == WeatherSymbol::Thunderstorm ? 0x7BEF : 0xBDF7;
  const int16_t motion = animate
                             ? static_cast<int16_t>((millis() / 180) % 4)
                             : 0;
  const bool cloud =
      symbol == WeatherSymbol::PartlyCloudy ||
      symbol == WeatherSymbol::Cloudy || symbol == WeatherSymbol::Rain ||
      symbol == WeatherSymbol::Snow ||
      symbol == WeatherSymbol::Thunderstorm ||
      symbol == WeatherSymbol::Unknown;

  if (symbol == WeatherSymbol::Clear ||
      symbol == WeatherSymbol::PartlyCloudy) {
    const int16_t sunX =
        cx + (symbol == WeatherSymbol::Clear ? 0 : 5 * unit);
    const int16_t sunY =
        cy + (symbol == WeatherSymbol::Clear ? 0 : -4 * unit);
    const int16_t radius = 4 * unit;
    const int16_t pulse =
        animate ? static_cast<int16_t>((millis() / 300) % 3) : 0;
    tftPtr->drawCircle(sunX, sunY, radius + pulse, 0xFEA0);
    tftPtr->fillCircle(sunX, sunY, radius - 1, 0xFEA0);
  }

  if (cloud) {
    tftPtr->fillCircle(cx - 4 * unit, cy + unit, 4 * unit, cloudColor);
    tftPtr->fillCircle(cx, cy - 2 * unit, 5 * unit, cloudColor);
    tftPtr->fillCircle(cx + 5 * unit, cy + unit, 3 * unit, cloudColor);
    tftPtr->fillRoundRect(cx - 7 * unit, cy, 15 * unit, 5 * unit,
                          2 * unit, cloudColor);
  }

  if (symbol == WeatherSymbol::Fog) {
    const int16_t yOffset = 2 * unit;
    tftPtr->drawFastHLine(cx - 6 * unit, cy - yOffset, 12 * unit, 0xBDF7);
    tftPtr->drawFastHLine(cx - 4 * unit, cy, 10 * unit, 0xBDF7);
    tftPtr->drawFastHLine(cx - 6 * unit, cy + yOffset, 12 * unit, 0xBDF7);
  } else if (showPrecipitation && symbol == WeatherSymbol::Rain) {
    const int16_t startY = cy + 6 * unit + motion % (2 * unit + 1);
    tftPtr->drawLine(cx - 4 * unit, startY, cx - 5 * unit,
                     startY + 2 * unit, COLOR_ACCENT);
    tftPtr->drawLine(cx + motion, startY - unit, cx + motion - unit,
                     startY + unit, COLOR_ACCENT);
  } else if (showPrecipitation && symbol == WeatherSymbol::Snow) {
    const int16_t y = cy + 7 * unit + motion % (2 * unit + 1);
    tftPtr->drawPixel(cx - 5 * unit, y, ST77XX_WHITE);
    tftPtr->drawPixel(cx, y - unit, ST77XX_WHITE);
    tftPtr->drawPixel(cx + 5 * unit, y, ST77XX_WHITE);
  } else if (symbol == WeatherSymbol::Thunderstorm) {
    tftPtr->drawLine(cx + unit, cy + 3 * unit, cx - 2 * unit,
                     cy + 7 * unit, 0xFEA0);
    tftPtr->drawLine(cx - 2 * unit, cy + 7 * unit, cx + unit,
                     cy + 7 * unit, 0xFEA0);
    tftPtr->drawLine(cx + unit, cy + 7 * unit, cx - unit,
                     cy + 10 * unit, 0xFEA0);
  }
}

void drawWeatherIcon(int weatherCode) {
  drawWeatherSymbol(weatherCode, 101, 54, 2, true);
}

void drawHourlyWeatherIcon(int weatherCode, int16_t cx, int16_t cy) {
  drawWeatherSymbol(weatherCode, cx, cy, 1, false);
}

void drawDailyWeatherIcon(int weatherCode, int16_t cx, int16_t cy) {
  drawWeatherSymbol(weatherCode, cx, cy, 1, false, false);
}

void drawWeatherStats(const TftDisplay::WeatherData &weather) {
  const char *labelsLeft[] = {
      TftDisplay::text(activeLanguage, TftDisplay::TextId::Feel),
      TftDisplay::text(activeLanguage, TftDisplay::TextId::Wind), "UV"};
  const char *labelsRight[] = {
      TftDisplay::text(activeLanguage, TftDisplay::TextId::Humidity),
      TftDisplay::text(activeLanguage, TftDisplay::TextId::Rain),
      TftDisplay::text(activeLanguage, TftDisplay::TextId::Pressure)};
  char valuesLeft[3][12];
  char valuesRight[3][12];
  snprintf(valuesLeft[0], sizeof(valuesLeft[0]), "%.0fC",
           weather.apparentTemperatureC);
  snprintf(valuesLeft[1], sizeof(valuesLeft[1]), "%.0f%s/%.0f",
           weather.windSpeedKmh,
           windDirectionLabel(weather.windDirectionDegrees),
           weather.windGustKmh);
  snprintf(valuesLeft[2], sizeof(valuesLeft[2]), "%.1f%s", weather.uvIndex,
           uvIndexLabel(weather.uvIndex));
  snprintf(valuesRight[0], sizeof(valuesRight[0]), "%.0f%%",
           weather.humidityPercent);
  snprintf(valuesRight[1], sizeof(valuesRight[1]), "%.1fmm",
           weather.precipitationMm);
  snprintf(valuesRight[2], sizeof(valuesRight[2]), "%.0f",
           weather.pressureHpa);

  for (uint8_t row = 0; row < 3; ++row) {
    const int16_t y = 76 + row * 24;
    const uint16_t valueColor = row == 2 ? COLOR_ACCENT : ST77XX_WHITE;
    tftPtr->drawRoundRect(5, y, 56, 24, 4, 0x2B4D);
    tftPtr->drawRoundRect(67, y, 56, 24, 4, 0x2B4D);
    drawCenteredTextInBox(labelsLeft[row], 5, y, 56, 12, 0xBDF7, 0x0864);
    drawCenteredTextInBox(valuesLeft[row], 5, y + 12, 56, 12, valueColor,
                          0x0864);
    drawCenteredTextInBox(labelsRight[row], 67, y, 56, 12, 0xBDF7, 0x0864);
    drawCenteredTextInBox(valuesRight[row], 67, y + 12, 56, 12, valueColor,
                          0x0864);
  }
}

void drawHourlyForecast(const TftDisplay::WeatherData &weather) {
  float minimumTemperature = weather.hourly[0].temperatureC;
  float maximumTemperature = minimumTemperature;
  for (uint8_t index = 1; index < TftDisplay::WEATHER_HOURLY_COUNT; ++index) {
    minimumTemperature =
        fminf(minimumTemperature, weather.hourly[index].temperatureC);
    maximumTemperature =
        fmaxf(maximumTemperature, weather.hourly[index].temperatureC);
  }
  const float temperatureRange = maximumTemperature - minimumTemperature;

  for (uint8_t index = 0; index < TftDisplay::WEATHER_HOURLY_COUNT; ++index) {
    const TftDisplay::HourlyForecast &forecast = weather.hourly[index];
    const int16_t rowY = 35 + index * 20;
    const uint16_t rowColor = index % 2 == 0 ? 0x10A2 : 0x0864;
    tftPtr->fillRoundRect(3, rowY, SCREEN_W - 6, 19, 4, rowColor);

    String timeLabel;
    if (index == 0) {
      timeLabel = TftDisplay::text(activeLanguage,
                                   TftDisplay::TextId::Today);
    } else {
      timeLabel = String("+") + String(index) + "H";
    }
    drawTextAt(timeLabel, 5, rowY + 4, 0xBDF7, rowColor);

    drawHourlyWeatherIcon(forecast.weatherCode, 42, rowY + 9);

    char temperature[8];
    snprintf(temperature, sizeof(temperature), "%.0fC",
             forecast.temperatureC);
    drawTextAt(temperature, 52, rowY + 4, ST77XX_WHITE, rowColor);

    constexpr int16_t barX = 78;
    constexpr int16_t barWidth = 16;
    tftPtr->fillRoundRect(barX, rowY + 8, barWidth, 3, 1, 0x2B4D);
    float position = temperatureRange > 0.01f
                         ? (forecast.temperatureC - minimumTemperature) /
                               temperatureRange
                         : 0.5f;
    position = fmaxf(0.0f, fminf(1.0f, position));
    const int16_t markerX =
        barX + static_cast<int16_t>(lroundf(position * (barWidth - 4)));
    tftPtr->fillRoundRect(markerX, rowY + 6, 4, 7, 2, COLOR_ORANGE);

    char precipitation[5];
    const unsigned int rainPercent = static_cast<unsigned int>(
        lroundf(fmaxf(0.0f, fminf(100.0f,
                                 forecast.precipitationProbability))));
    snprintf(precipitation, sizeof(precipitation), "%u%%", rainPercent);
    drawTextAt(precipitation, 100, rowY + 4,
               rainPercent > 0 ? COLOR_ACCENT : 0xBDF7, rowColor);
  }
}

const char *weekdayLabel(uint8_t weekday) {
  const TftDisplay::TextId weekdayIds[] = {
      TftDisplay::TextId::Sunday,    TftDisplay::TextId::Monday,
      TftDisplay::TextId::Tuesday,   TftDisplay::TextId::Wednesday,
      TftDisplay::TextId::Thursday,  TftDisplay::TextId::Friday,
      TftDisplay::TextId::Saturday};
  if (weekday >= sizeof(weekdayIds) / sizeof(weekdayIds[0])) {
    return TftDisplay::text(activeLanguage, TftDisplay::TextId::CondUnknown);
  }
  return TftDisplay::text(activeLanguage, weekdayIds[weekday]);
}

void drawDailyForecast(const TftDisplay::WeatherData &weather) {
  float lowestTemperature = weather.daily[0].minimumTemperatureC;
  float highestTemperature = weather.daily[0].maximumTemperatureC;
  for (uint8_t index = 1; index < TftDisplay::WEATHER_DAILY_COUNT; ++index) {
    lowestTemperature =
        fminf(lowestTemperature, weather.daily[index].minimumTemperatureC);
    highestTemperature =
        fmaxf(highestTemperature, weather.daily[index].maximumTemperatureC);
  }
  const float temperatureRange = highestTemperature - lowestTemperature;

  for (uint8_t index = 0; index < TftDisplay::WEATHER_DAILY_COUNT; ++index) {
    const TftDisplay::DailyForecast &forecast = weather.daily[index];
    const int16_t rowY = 33 + index * 18;
    const uint16_t rowColor = index % 2 == 0 ? 0x10A2 : 0x0864;
    tftPtr->fillRoundRect(3, rowY, SCREEN_W - 6, 17, 3, rowColor);

    drawTextAt(weekdayLabel(forecast.weekday), 3, rowY + 3, 0xBDF7,
               rowColor);

    drawDailyWeatherIcon(forecast.weatherCode, 30, rowY + 4);
    const unsigned int rainPercent = static_cast<unsigned int>(
        lroundf(fmaxf(0.0f, fminf(100.0f,
                                 forecast.precipitationProbability))));
    char precipitation[5];
    snprintf(precipitation, sizeof(precipitation), "%u%%", rainPercent);
    drawTextAt(precipitation, 40, rowY + 3, COLOR_ACCENT, rowColor);

    char minimum[8];
    char maximum[8];
    snprintf(minimum, sizeof(minimum), "%.0fC",
             forecast.minimumTemperatureC);
    snprintf(maximum, sizeof(maximum), "%.0fC",
             forecast.maximumTemperatureC);
    tftPtr->setTextColor(0xBDF7, rowColor);
    tftPtr->setCursor(65, rowY + 5);
    tftPtr->print(minimum);

    constexpr int16_t barX = 90;
    constexpr int16_t barWidth = 9;
    const int16_t barY = rowY + 7;
    tftPtr->fillRoundRect(barX, barY, barWidth, 2, 1, 0x2B4D);
    float lowPosition =
        temperatureRange > 0.01f
            ? (forecast.minimumTemperatureC - lowestTemperature) /
                  temperatureRange
            : 0.5f;
    float highPosition =
        temperatureRange > 0.01f
            ? (forecast.maximumTemperatureC - lowestTemperature) /
                  temperatureRange
            : 0.5f;
    lowPosition = fmaxf(0.0f, fminf(1.0f, lowPosition));
    highPosition = fmaxf(lowPosition, fminf(1.0f, highPosition));
    const int16_t rangeStart =
        barX + static_cast<int16_t>(lroundf(lowPosition * (barWidth - 1)));
    const int16_t rangeEnd =
        barX + static_cast<int16_t>(lroundf(highPosition * (barWidth - 1)));
    tftPtr->drawFastHLine(rangeStart, barY, rangeEnd - rangeStart + 1,
                          COLOR_WARN);
    tftPtr->fillCircle(rangeStart, barY, 1, COLOR_ACCENT);
    tftPtr->fillCircle(rangeEnd, barY, 1, COLOR_ORANGE);

    tftPtr->setTextColor(ST77XX_WHITE, rowColor);
    tftPtr->setCursor(101, rowY + 5);
    tftPtr->print(maximum);
  }
}

void drawWeatherScreen(const TftDisplay::FrameState &state, bool fullClear) {
  static TftDisplay::WeatherPage lastPage =
      static_cast<TftDisplay::WeatherPage>(255);
  static uint32_t lastWeatherRevision = UINT32_MAX;
  static bool lastWifiConnected = false;
  static bool lastGpsFix = false;
  static bool lastWeatherFetchFailed = false;
  static int lastWeatherErrorCode = 0;
  static unsigned long lastIconFrameAt = 0;
  const bool animateIcon =
      state.weather.available &&
      state.weatherPage == TftDisplay::WeatherPage::Current &&
      millis() - lastIconFrameAt >= 120;
  const bool changed =
      state.weatherPage != lastPage ||
      state.weather.revision != lastWeatherRevision ||
      state.wifiConnected != lastWifiConnected ||
      state.gpsFix != lastGpsFix ||
      state.weatherFetchFailed != lastWeatherFetchFailed ||
      state.weatherErrorCode != lastWeatherErrorCode;
  if (!fullClear && !changed) {
    if (animateIcon) {
      tftPtr->fillRect(83, 33, 39, 43, 0x0864);
      drawWeatherIcon(state.weather.weatherCode);
      lastIconFrameAt = millis();
    }
    return;
  }

  lastPage = state.weatherPage;
  lastWeatherRevision = state.weather.revision;
  lastWifiConnected = state.wifiConnected;
  lastGpsFix = state.gpsFix;
  lastWeatherFetchFailed = state.weatherFetchFailed;
  lastWeatherErrorCode = state.weatherErrorCode;
  if (state.weather.available &&
      state.weatherPage == TftDisplay::WeatherPage::Current) {
    lastIconFrameAt = millis();
  }

  drawWeatherBackdrop();
  drawHeader(state);
  if (state.weatherPage == TftDisplay::WeatherPage::Current) {
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::WeatherNow),
                     19, 1, COLOR_ACCENT);
  } else if (state.weatherPage == TftDisplay::WeatherPage::Hourly) {
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::Next6Hours),
                     19, 1, COLOR_ACCENT);
  } else {
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::SevenDayForecast),
                     19, 1, COLOR_ACCENT);
  }

  if (!state.gpsFix || !state.wifiConnected || !state.weather.available) {
    tftPtr->fillRoundRect(10, 58, 108, 38, 7, 0x10A2);
    drawCenteredText(
        TftDisplay::text(
            activeLanguage,
            !state.gpsFix ? TftDisplay::TextId::WaitGps
                          : !state.wifiConnected ? TftDisplay::TextId::WaitWifi
                          : state.weatherFetchFailed
                              ? TftDisplay::TextId::WeatherError
                              : TftDisplay::TextId::LoadingWeather),
                     73, 1, COLOR_WARN);
    if (state.gpsFix && state.wifiConnected && state.weatherFetchFailed) {
      const char* stage = "ERR";
      switch (state.weatherFailureStage) {
        case TftDisplay::WeatherFailureStage::Url: stage = "URL"; break;
        case TftDisplay::WeatherFailureStage::Lock: stage = "LOCK"; break;
        case TftDisplay::WeatherFailureStage::Memory: stage = "MEM"; break;
        case TftDisplay::WeatherFailureStage::Tls: stage = "TLS"; break;
        case TftDisplay::WeatherFailureStage::Write: stage = "WRITE"; break;
        case TftDisplay::WeatherFailureStage::Buffer: stage = "BUFFER"; break;
        case TftDisplay::WeatherFailureStage::Read: stage = "READ"; break;
        case TftDisplay::WeatherFailureStage::Json: stage = "JSON"; break;
        case TftDisplay::WeatherFailureStage::Mqtt: stage = "MQTT"; break;
        default: break;
      }
      char errorCode[24];
      snprintf(errorCode, sizeof(errorCode), "%s %d",
               stage, state.weatherErrorCode);
      drawCenteredText(errorCode, 85, 1, COLOR_WARN);
    }
  } else if (state.weatherPage == TftDisplay::WeatherPage::Current) {
    drawCenteredText(weatherConditionLabel(state.weather.weatherCode), 33, 1,
                     0xBDF7);
    char temperature[12];
    snprintf(temperature, sizeof(temperature), "%.0fC",
             state.weather.temperatureC);
    tftPtr->setTextSize(3);
    tftPtr->setTextColor(COLOR_ACCENT, 0x0864);
    tftPtr->setCursor(10, 45);
    tftPtr->print(temperature);
    tftPtr->fillRect(83, 33, 39, 43, 0x0864);
    drawWeatherIcon(state.weather.weatherCode);
    drawWeatherStats(state.weather);
    const String sunTimes =
        String(TftDisplay::text(activeLanguage, TftDisplay::TextId::Sunrise)) +
        ":" + state.weather.sunrise + " " +
        TftDisplay::text(activeLanguage, TftDisplay::TextId::Sunset) + ":" +
        state.weather.sunset;
    drawCenteredText(sunTimes, 148, 1, 0xBDF7);
  } else if (state.weatherPage == TftDisplay::WeatherPage::Hourly) {
    drawHourlyForecast(state.weather);
  } else {
    drawDailyForecast(state.weather);
  }

}

void drawMapTypeMenu(const TftDisplay::FrameState &state, bool fullClear) {
  static uint8_t lastSelection = 0xFF;
  const bool redraw = fullClear || state.mapTypeSelection != lastSelection;
  if (!redraw && !menuBounceActive) return;
  lastSelection = state.mapTypeSelection;
  const char *mapLabels[] = {
      TftDisplay::text(activeLanguage, TftDisplay::TextId::OpenStreetMap),
      TftDisplay::text(activeLanguage, TftDisplay::TextId::TaiwanMap)};
  constexpr int16_t CARD_Y[] = {52, 99};
  if (redraw) {
    if (fullClear) {
      drawEmbeddedJpeg({MAP_TYPE_JPG, sizeof(MAP_TYPE_JPG)}, 0, 0);
    }
    tftPtr->fillRect(0, 0, SCREEN_W, 20, COLOR_HEADER_BG);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::MapType),
                     6, 1, ST77XX_WHITE);

    for (uint8_t index = 0; index < 2; ++index) {
      drawMenuCard(mapLabels[index], CARD_Y[index],
                   index == state.mapTypeSelection);
    }
  }

  const int16_t rowY = CARD_Y[state.mapTypeSelection];
  const unsigned long elapsed = millis() - menuBounceStartedAt;
  drawMenuCard(mapLabels[state.mapTypeSelection], rowY, true);
  drawBouncingSelection(rowY + 2, 8, SCREEN_W - 16, 25, 14, elapsed);
  if (elapsed >= TftDisplay::DISPLAY_TRANSITION_MS) menuBounceActive = false;
}

void drawMapView(const TftDisplay::FrameState &state, bool fullClear) {
  if (fullClear) tftPtr->fillScreen(COLOR_BG);
  drawHeader(state);

#if OSM_MAP_ENABLED
  constexpr int16_t mapY = 14;
  if (state.gpsFix) {
    if (mapHasSeenGpsFix && !previousMapGpsFix) {
      refreshMapAfterGpsRecovery = true;
    }
    mapHasSeenGpsFix = true;
  }
  previousMapGpsFix = state.gpsFix;

  if (state.gpsFix && state.wifiConnected && state.timeSynchronized) {
    if (mapInitializationEnabled &&
        (!mapInitializationAttempted ||
         (!mapInitialized && OsmMap::lastError() == 12 &&
          millis() - lastMapRetryMs >= 30000))) {
      mapInitializationAttempted = true;
      lastMapRetryMs = millis();
      mapInitialized = OsmMap::begin();
    }
    if (mapInitialized && refreshMapAfterGpsRecovery) {
      if (OsmMap::status() != OsmMap::Status::Loading &&
          OsmMap::request(state.latitude, state.longitude,
                          OsmMap::DEFAULT_ZOOM, state.mapType)) {
        refreshMapAfterGpsRecovery = false;
        lastMapRetryMs = millis();
      }
    } else if (mapInitialized &&
               !OsmMap::hasTileFor(state.latitude, state.longitude,
                                   OsmMap::DEFAULT_ZOOM, state.mapType)) {
      if (OsmMap::request(state.latitude, state.longitude, OsmMap::DEFAULT_ZOOM,
                          state.mapType)) {
        lastMapRetryMs = millis();
      }
    } else if (mapInitialized &&
               OsmMap::status() == OsmMap::Status::Error &&
               millis() - lastMapRetryMs >= 5000) {
      lastMapRetryMs = millis();
      OsmMap::request(state.latitude, state.longitude, OsmMap::DEFAULT_ZOOM,
                      state.mapType);
    }


  }

  const OsmMap::Status mapSt = OsmMap::status();
  if (!state.gpsFix) {
    tftPtr->fillRect(0, mapY, OsmMap::MAP_WIDTH, OsmMap::MAP_HEIGHT, COLOR_BG);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::PleaseFixGps),
                     65, 1, COLOR_WARN);
  } else if (!state.wifiConnected) {
    tftPtr->fillRect(0, mapY, OsmMap::MAP_WIDTH, OsmMap::MAP_HEIGHT, COLOR_BG);
    if (state.wifiConnectionLost) {
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::WifiDisconnected),
                       65, 1, COLOR_WARN);
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::Reconnecting),
                       80, 1, 0xBDF7);
    } else {
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::ConnectingWifi),
                       65, 1, COLOR_ACCENT);
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::MapWaitsWifi),
                       80, 1, 0xBDF7);
    }
  } else if (mapSt == OsmMap::Status::Ready) {
    if (fullClear || lastDrawnMapRev != OsmMap::revision()) {
      if (OsmMap::draw(*tftPtr, 0, mapY, state.mapMagnification)) {
        lastDrawnMapRev = OsmMap::revision();
        constexpr int16_t cx = OsmMap::MAP_WIDTH / 2;
        constexpr int16_t cy = mapY + OsmMap::MAP_HEIGHT / 2;
        tftPtr->fillCircle(cx, cy, 4, ST77XX_WHITE);
        tftPtr->fillCircle(cx, cy, 3, ST77XX_RED);
      }
    }
  } else {
    tftPtr->fillRect(0, mapY, OsmMap::MAP_WIDTH, OsmMap::MAP_HEIGHT, COLOR_BG);
    if (!state.timeSynchronized) {
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::MapSyncTime),
                       65, 1, COLOR_ACCENT);
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::MapBeforeTime),
                       80, 1, 0xBDF7);
    } else if (mapSt == OsmMap::Status::Loading) {
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::DownloadMap),
                       70, 1, COLOR_ACCENT);
    } else if (mapSt == OsmMap::Status::Error) {
      char errBuf[48];
      snprintf(errBuf, sizeof(errBuf),
               TftDisplay::text(activeLanguage,
                                TftDisplay::TextId::MapErrorFormat),
               OsmMap::lastError());
      drawCenteredText(errBuf, 65, 1, COLOR_ERR);
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::RetryMap),
                       80, 1, 0xBDF7);
    } else if (mapSt == OsmMap::Status::Unavailable) {
      char errBuf[48];
      snprintf(errBuf, sizeof(errBuf),
               TftDisplay::text(activeLanguage,
                                TftDisplay::TextId::MapInitErrorFormat),
               OsmMap::lastError());
      drawCenteredText(errBuf, 65, 1, COLOR_ERR);
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::CheckSerial),
                       80, 1, 0xBDF7);
    } else {
      drawCenteredText(TftDisplay::text(activeLanguage,
                                        TftDisplay::TextId::PreparingMap),
                       70, 1, 0xBDF7);
    }
  }
#else
  tftPtr->fillRect(0, 14, SCREEN_W, 130, COLOR_BG);
  if (!state.gpsFix) {
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::PleaseFixGps),
                     65, 1, COLOR_WARN);
  } else if (!state.wifiConnected) {
    drawCenteredText(TftDisplay::text(
                         activeLanguage,
                         state.wifiConnectionLost
                             ? TftDisplay::TextId::WifiDisconnected
                             : TftDisplay::TextId::ConnectingWifi),
                     65, 1, COLOR_WARN);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::MapDisabled),
                     80, 1, 0xBDF7);
  } else {
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::WifiConnected),
                     65, 1, COLOR_OK);
    drawCenteredText(TftDisplay::text(activeLanguage,
                                      TftDisplay::TextId::MapDisabled),
                     80, 1, 0xBDF7);
  }
#endif

  tftPtr->fillRect(0, 144, SCREEN_W, 16, COLOR_HEADER_BG);
  tftPtr->setTextSize(1);
  tftPtr->setTextColor(ST77XX_WHITE, COLOR_HEADER_BG);
  tftPtr->setCursor(2, 148);
  if (state.gpsFix) {
  char coordBuf[28];
  snprintf(coordBuf, sizeof(coordBuf), "%.6f,%.6f",
           state.latitude, state.longitude);
  tftPtr->print(coordBuf);
} else {
  tftPtr->print(TftDisplay::text(activeLanguage,
                                TftDisplay::TextId::GpsNoFix));
  }
}

void drawFallAlarm(const TftDisplay::FrameState &state) {
  bool blink = ((millis() / 300) % 2) == 0;
  tftPtr->fillScreen(blink ? ST77XX_RED : COLOR_BG);
  uint16_t fg = blink ? COLOR_WARN : ST77XX_RED;

  drawCenteredShadowText(
      TftDisplay::text(activeLanguage, TftDisplay::TextId::Fall), 16, 2, fg);
  drawCenteredShadowText(
      TftDisplay::text(activeLanguage, TftDisplay::TextId::Alarm), 44, 2, fg);

  if (state.gpsFix) {
    char buf[28];
    snprintf(buf, sizeof(buf), "%.5f, %.5f", state.latitude, state.longitude);
    drawCenteredShadowText(buf, 82, 1, blink ? ST77XX_WHITE : COLOR_WARN);
  } else {
    drawCenteredShadowText(
        TftDisplay::text(activeLanguage, TftDisplay::TextId::GpsNoFix), 82, 1,
        blink ? ST77XX_WHITE : COLOR_WARN);
  }

  drawCenteredShadowText(
      TftDisplay::text(activeLanguage, TftDisplay::TextId::HelpNeeded), 110, 2,
      fg);
}

const char *displayTitle(TftDisplay::DisplayScene scene,
                         const TftDisplay::FrameState &state) {
  switch (scene) {
    case TftDisplay::DisplayScene::Startup:
      return TftDisplay::text(activeLanguage,
                              TftDisplay::TextId::SplashName);
    case TftDisplay::DisplayScene::GpsSearching:
      return TftDisplay::text(activeLanguage,
                              TftDisplay::TextId::GpsSearching);
    case TftDisplay::DisplayScene::GpsFixProgress:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::GpsLocked);
    case TftDisplay::DisplayScene::Home:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::WatchHome);
    case TftDisplay::DisplayScene::FunctionMenu:
      return TftDisplay::text(activeLanguage,
                              TftDisplay::TextId::FunctionMenu);
    case TftDisplay::DisplayScene::AlarmClock:
      return TftDisplay::text(activeLanguage,
                              TftDisplay::TextId::AlarmClock);
    case TftDisplay::DisplayScene::AlarmEditor:
      return TftDisplay::text(
          activeLanguage, state.alarmEditField < 3
                              ? TftDisplay::TextId::AlarmEditorDate
                              : TftDisplay::TextId::AlarmEditorTime);
    case TftDisplay::DisplayScene::MapTypeMenu:
      return TftDisplay::text(
          activeLanguage, state.mapTypeSelection == 0
                              ? TftDisplay::TextId::OpenStreetMap
                              : TftDisplay::TextId::TaiwanMap);
    case TftDisplay::DisplayScene::Weather:
      switch (state.weatherPage) {
        case TftDisplay::WeatherPage::Hourly:
          return TftDisplay::text(activeLanguage,
                                  TftDisplay::TextId::Next6Hours);
        case TftDisplay::WeatherPage::Daily:
          return TftDisplay::text(activeLanguage,
                                  TftDisplay::TextId::SevenDayForecast);
        case TftDisplay::WeatherPage::Current:
        default:
          return TftDisplay::text(activeLanguage,
                                  TftDisplay::TextId::WeatherNow);
      }
    case TftDisplay::DisplayScene::LanguageMenu:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::Language);
    case TftDisplay::DisplayScene::LanguageConfirm:
      return TftDisplay::text(activeLanguage,
                              TftDisplay::TextId::ConfirmSwitch);
        case TftDisplay::DisplayScene::WifiNotConfigured:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::WifiNotConfigured);
    case TftDisplay::DisplayScene::WifiConnecting:
    case TftDisplay::DisplayScene::WifiOffline:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::ConnectingWifi);
    case TftDisplay::DisplayScene::WifiOnline:
    case TftDisplay::DisplayScene::TimeSyncing:
    case TftDisplay::DisplayScene::TimeSyncFailed:
    case TftDisplay::DisplayScene::CloudNotConfigured:
    case TftDisplay::DisplayScene::CloudConnecting:
    case TftDisplay::DisplayScene::CloudOnline:
    case TftDisplay::DisplayScene::CloudError:
    case TftDisplay::DisplayScene::CloudUploading:
    case TftDisplay::DisplayScene::CommandReceived:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::WifiConnected);
    case TftDisplay::DisplayScene::MapLoading:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::DownloadMap);
    case TftDisplay::DisplayScene::MapDisplay:
    case TftDisplay::DisplayScene::MapUnavailable:
    default:
      return TftDisplay::text(activeLanguage, TftDisplay::TextId::Map);
  }
}


void drawTextTransition(unsigned long elapsed) {
  constexpr unsigned long EXIT_MS = 150;
  constexpr unsigned long TOTAL_MS = TftDisplay::DISPLAY_TRANSITION_MS;
  if (elapsed >= TOTAL_MS) return;

  tftPtr->fillRoundRect(5, 15, SCREEN_W - 10, 18, 5, COLOR_HEADER_BG);
  tftPtr->drawRoundRect(5, 15, SCREEN_W - 10, 18, 5, COLOR_ACCENT);

  if (elapsed < EXIT_MS) {
    const int16_t y = 17 + static_cast<int16_t>(elapsed * 5 / EXIT_MS);
    drawCenteredShadowText(transitionFromTitle, y, 1, 0xBDF7);
  } else {
    const unsigned long enterElapsed = elapsed - EXIT_MS;
    const unsigned long enterDuration = TOTAL_MS - EXIT_MS;
    const int16_t y = 25 - static_cast<int16_t>(enterElapsed * 8 /
                                                enterDuration);
    drawCenteredShadowText(transitionToTitle, y, 1, ST77XX_WHITE);
  }

  const int16_t sweepX =
      static_cast<int16_t>((elapsed * SCREEN_W) / TOTAL_MS);
  const int16_t sweepWidth = sweepX > 10 ? sweepX - 10 : 1;
  tftPtr->drawFastHLine(12, 30, sweepWidth, COLOR_ACCENT);
}
} // namespace

bool TftDisplay::begin(TwoWire &wire, uint8_t i2cAddr, bool initializeMap) {
  (void)wire;
  (void)i2cAddr;
  SPI.begin(18, -1, 23, TFT_CS);
  if (tftPtr == nullptr) {
    tftPtr = new Adafruit_ST7735(TFT_CS, TFT_DC, TFT_RST);
  }
  tftPtr->initR(INITR_BLACKTAB);
  tftPtr->setSPISpeed(27000000);
  tftPtr->setRotation(0);
  tftPtr->fillScreen(COLOR_BG);
  constexpr uint8_t DEFAULT_LANG_INDEX =
      static_cast<uint8_t>(Language::TraditionalChinese);
  Preferences preferences;
  if (preferences.begin("smartfall", true)) {
    const uint8_t savedLanguage =
        preferences.getUChar("language", DEFAULT_LANG_INDEX);
    preferences.end();
    if (savedLanguage < LANGUAGE_COUNT) {
      activeLanguage = static_cast<Language>(savedLanguage);
    } else {
      activeLanguage = Language::TraditionalChinese;
    }
  } else {
    activeLanguage = Language::TraditionalChinese;
  }

#if OSM_MAP_ENABLED
  mapInitializationEnabled = initializeMap;
  mapInitializationAttempted = false;
  mapInitialized = false;
#else
  (void)initializeMap;
#endif
  initialized = true;
  return true;
}

TftDisplay::Language TftDisplay::currentLanguage() {
  return activeLanguage;
}

void TftDisplay::setLanguage(Language language) {
  const uint8_t languageIndex = static_cast<uint8_t>(language);
  if (languageIndex >= LANGUAGE_COUNT) {
    Serial.printf("Rejected invalid language index %u.\n",
                  static_cast<unsigned>(languageIndex));
    return;
  }
  activeLanguage = language;

  Preferences preferences;
  if (!preferences.begin("smartfall", false)) {
    Serial.println("Could not open language preference for writing.");
    return;
  }
  const size_t bytesWritten = preferences.putUChar("language", languageIndex);
  preferences.end();
  if (bytesWritten != sizeof(languageIndex)) {
    Serial.println("Could not persist language preference.");
  }
}

void TftDisplay::drawWifiTestStatus(const String &status, bool connected,
                                    const String &ssid,
                                    const String &ipAddress) {
  if (!initialized || tftPtr == nullptr) return;

  tftPtr->fillScreen(COLOR_BG);
  drawCenteredText(TftDisplay::text(activeLanguage,
                                    TftDisplay::TextId::WifiTest),
                   24, activeLanguage == Language::English ? 2 : 1,
                   COLOR_ACCENT);
  TftDisplay::TextId statusId = TftDisplay::TextId::Connecting;
  if (connected) {
    statusId = TftDisplay::TextId::Connected;
  } else if (status == "CHECK CONFIG") {
    statusId = TftDisplay::TextId::CheckConfig;
  } else if (status == "SSID NOT FOUND") {
    statusId = TftDisplay::TextId::SsidNotFound;
  } else if (status == "CONNECT FAILED") {
    statusId = TftDisplay::TextId::ConnectFailed;
  } else if (status == "CONNECTION LOST") {
    statusId = TftDisplay::TextId::ConnectionLost;
  } else if (status == "DISCONNECTED") {
    statusId = TftDisplay::TextId::Disconnected;
  }
  drawCenteredText(TftDisplay::text(activeLanguage, statusId), 62, 1,
                   connected ? COLOR_OK : COLOR_WARN);
  if (connected) {
    drawTextAt(String(TftDisplay::text(activeLanguage,
                                       TftDisplay::TextId::Ssid)) +
                   ":",
               4, 94, ST77XX_WHITE, COLOR_BG);
    drawTextAt(utf8PrefixWithinWidth(ssid, SCREEN_W - 8), 4, 108,
               ST77XX_WHITE, COLOR_BG);
    drawTextAt(String(TftDisplay::text(activeLanguage,
                                       TftDisplay::TextId::IpAddress)) +
                   ":",
               4, 124, ST77XX_WHITE, COLOR_BG);
    drawTextAt(ipAddress, 4, 138, ST77XX_WHITE, COLOR_BG);
  }
}

void TftDisplay::draw(DisplayScene scene,
                      unsigned long sceneStartedAt,
                      unsigned long gpsSearchStartedAt,
                      const FrameState &state,
                      bool force) {
  if (!initialized || tftPtr == nullptr) return;

  const unsigned long now = millis();
  if (!force && (now - lastDrawMs < DISPLAY_FRAME_INTERVAL_MS)) {
    return;
  }
  lastDrawMs = now;

  if (state.gpsFix) gpsHasEverFixed = true;
  if (state.alarmTriggered) {
    lastAlarmState = true;
    transitionActive = false;
    drawFallAlarm(state);
    return;
  }

  const bool gpsDisconnected = gpsHasEverFixed && !state.gpsFix;
  const bool sceneChanged = scene != lastScene;
  static Language lastRenderedLanguage = Language::Count;
  const bool languageChanged = activeLanguage != lastRenderedLanguage;
  const bool selectionChanged =
      (scene == DisplayScene::Weather &&
       state.weatherPage != lastTransitionWeatherPage) ||
      (scene == DisplayScene::FunctionMenu &&
       state.menuSelection != lastTransitionMenuSelection) ||
      (scene == DisplayScene::MapTypeMenu &&
       state.mapTypeSelection != lastTransitionMapSelection) ||
      (scene == DisplayScene::LanguageMenu &&
       state.languageSelection != lastTransitionLanguageSelection) ||
      (scene == DisplayScene::LanguageConfirm &&
       state.languageConfirmSelection !=
           lastTransitionLanguageConfirmSelection) ||
      (scene == DisplayScene::AlarmEditor &&
       (state.alarmEditField < 3) !=
           (lastTransitionAlarmEditorPage < 3));
  const bool disconnectedChanged =
      gpsDisconnected != lastGpsDisconnectedState;
  const bool transitionFinished =
      transitionActive &&
      now - transitionStartedAt >= DISPLAY_TRANSITION_MS;
  if (transitionFinished) transitionActive = false;
  const bool fullClear = force || lastAlarmState || sceneChanged ||
                         disconnectedChanged || languageChanged ||
                         transitionFinished;
  if (sceneChanged || selectionChanged || disconnectedChanged ||
      languageChanged) {
    transitionToTitle = gpsDisconnected
                            ? TftDisplay::text(activeLanguage,
                                               TftDisplay::TextId::GpsDisconnected)
                            : displayTitle(scene, state);
    transitionFromTitle =
        languageChanged ? transitionToTitle : lastTransitionTitle;
    transitionStartedAt = now;
    transitionActive =
        !languageChanged && scene != DisplayScene::FunctionMenu;
    lastTransitionTitle = transitionToTitle;
  }
  if (scene == DisplayScene::FunctionMenu) {
    menuBounceActive = false;
  } else if ((sceneChanged || selectionChanged) &&
      (scene == DisplayScene::MapTypeMenu ||
       scene == DisplayScene::LanguageMenu ||
       scene == DisplayScene::LanguageConfirm)) {
    menuBounceStartedAt = now;
    menuBounceActive = true;
  } else if (sceneChanged) {
    menuBounceActive = false;
  }
  lastTransitionWeatherPage = state.weatherPage;
  lastTransitionMenuSelection = state.menuSelection;
  lastTransitionMapSelection = state.mapTypeSelection;
  lastTransitionLanguageSelection = state.languageSelection;
  lastTransitionLanguageConfirmSelection = state.languageConfirmSelection;
  lastTransitionAlarmEditorPage = state.alarmEditField;
  lastAlarmState = false;
  lastScene = scene;
  lastRenderedLanguage = activeLanguage;
  lastGpsDisconnectedState = gpsDisconnected;

  if (gpsDisconnected) {
    drawGpsDisconnected(state, fullClear);
    if (transitionActive) {
      const unsigned long elapsed = now - transitionStartedAt;
      if (elapsed >= DISPLAY_TRANSITION_MS) {
        transitionActive = false;
      } else {
        drawTextTransition(elapsed);
      }
    }
    return;
  }

  const unsigned long sceneElapsed = now - sceneStartedAt;
  const unsigned long searchElapsed = (gpsSearchStartedAt > 0) ? (now - gpsSearchStartedAt) : sceneElapsed;

  switch (scene) {
    case DisplayScene::Startup:
      drawWalkSplash(sceneElapsed, fullClear);
      break;
    case DisplayScene::GpsSearching:
      drawGpsSearching(searchElapsed, state, fullClear);
      break;
    case DisplayScene::GpsFixProgress:
      drawGpsFixProgress(sceneElapsed, state, fullClear);
      break;
    case DisplayScene::Home:
      drawWatchHome(state, fullClear);
      break;
    case DisplayScene::FunctionMenu:
      drawFunctionMenu(state, fullClear);
      break;
    case DisplayScene::AlarmClock:
      drawAlarmClock(state, fullClear);
      break;
    case DisplayScene::AlarmEditor:
      drawAlarmEditor(state, fullClear);
      break;
    case DisplayScene::MapTypeMenu:
      drawMapTypeMenu(state, fullClear);
      break;
    case DisplayScene::LanguageMenu:
      drawLanguageMenu(state, fullClear);
      break;
    case DisplayScene::LanguageConfirm:
      drawLanguageConfirmation(state, fullClear);
      break;
    case DisplayScene::Weather:
      drawWeatherScreen(state, fullClear);
      break;
    case DisplayScene::WifiNotConfigured:
    case DisplayScene::WifiConnecting:
    case DisplayScene::WifiOnline:
    case DisplayScene::WifiOffline:
    case DisplayScene::TimeSyncing:
    case DisplayScene::TimeSyncFailed:
    case DisplayScene::CloudNotConfigured:
    case DisplayScene::CloudConnecting:
    case DisplayScene::CloudOnline:
    case DisplayScene::CloudError:
    case DisplayScene::CloudUploading:
    case DisplayScene::CommandReceived:
    case DisplayScene::MapLoading:
      drawMapLoading(state, fullClear);
      break;
    case DisplayScene::MapDisplay:
    case DisplayScene::MapUnavailable:
    default:
      drawMapView(state, fullClear);
      break;
  }

  if (transitionActive) {
    const unsigned long elapsed = now - transitionStartedAt;
    drawTextTransition(elapsed);
  }
}
