#pragma once

#include <Adafruit_ST7735.h>
#include <stdint.h>

namespace OsmMap {

static constexpr uint8_t DEFAULT_ZOOM = 17;
static constexpr uint16_t MAP_WIDTH = 128;
static constexpr uint16_t MAP_HEIGHT = 130;

enum class Status : uint8_t {
  Unavailable,
  Idle,
  Loading,
  Ready,
  Error
};

enum class MapType : uint8_t {
  OpenStreetMap,
  Rudy,
  Satellite,
  Automatic
};

bool begin();
bool request(double latitude, double longitude, uint8_t zoom,
             MapType mapType = MapType::Automatic);
bool hasTileFor(double latitude, double longitude, uint8_t zoom,
                MapType mapType = MapType::Automatic);
const char* mapTypeName(MapType mapType);
Status status();
int lastError();
bool hasContours();
uint32_t revision();
bool draw(Adafruit_ST7735& display, int16_t x, int16_t y,
          uint8_t magnification);

}  // namespace OsmMap

