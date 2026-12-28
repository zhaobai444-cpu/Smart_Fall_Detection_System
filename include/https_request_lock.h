#pragma once

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace HttpsRequestLock {

extern SemaphoreHandle_t mutex;

class Guard {
 public:
  explicit Guard(TickType_t timeout = portMAX_DELAY)
      : locked_(mutex != nullptr &&
                xSemaphoreTake(mutex, timeout) == pdTRUE) {}

  ~Guard() {
    if (locked_) xSemaphoreGive(mutex);
  }

  bool locked() const { return locked_; }

 private:
  bool locked_;
};

}  // namespace HttpsRequestLock
