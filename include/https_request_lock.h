#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace HttpsRequestLock {

extern SemaphoreHandle_t mutex;

class Guard {
 public:
  Guard()
      : locked_(mutex != nullptr &&
                xSemaphoreTake(mutex, portMAX_DELAY) == pdTRUE) {}

  ~Guard() {
    if (locked_) xSemaphoreGive(mutex);
  }

  bool locked() const { return locked_; }

 private:
  bool locked_;
};

}  // namespace HttpsRequestLock
