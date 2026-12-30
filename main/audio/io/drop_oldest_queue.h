#ifndef TWIN_A2DP_SINK_MAIN_AUDIO_IO_DROP_OLDEST_QUEUE_H_
#define TWIN_A2DP_SINK_MAIN_AUDIO_IO_DROP_OLDEST_QUEUE_H_

#include <cstddef>
#include <cstring>
#include <mutex>
#include <type_traits>

#include <esp_err.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

namespace twin_a2dp_sink {

// Bounded queue for one consumer whose producers never wait for space: when the
// queue is full, the oldest item is dropped. Slots are allocated once in
// Init(), preferably in PSRAM.
template <typename T>
class DropOldestQueue {
  static_assert(std::is_trivially_copyable<T>::value,
                "queue items are copied as raw memory");

 public:
  DropOldestQueue() = default;
  DropOldestQueue(const DropOldestQueue&) = delete;
  DropOldestQueue& operator=(const DropOldestQueue&) = delete;

  // Allocates `depth` slots. Must finish before any other call.
  esp_err_t Init(int depth) {
    if (depth <= 0) {
      return ESP_ERR_INVALID_ARG;
    }
    if (ready_ == nullptr) {
      ready_ = xSemaphoreCreateBinary();
      if (ready_ == nullptr) {
        return ESP_ERR_NO_MEM;
      }
    }
    const size_t bytes = sizeof(T) * static_cast<size_t>(depth);
    T* slots = static_cast<T*>(
        heap_caps_malloc_prefer(bytes, 2, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT,
                                MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (slots == nullptr) {
      return ESP_ERR_NO_MEM;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    heap_caps_free(slots_);
    slots_ = slots;
    depth_ = depth;
    head_ = 0;
    count_ = 0;
    return ESP_OK;
  }

  // Frees the slots. Later pushes are ignored and later pops time out. The
  // semaphore is kept, because a task may still be waiting on it.
  void Deinit() {
    std::lock_guard<std::mutex> lock(mutex_);
    heap_caps_free(slots_);
    slots_ = nullptr;
    depth_ = 0;
    head_ = 0;
    count_ = 0;
  }

  // Lets `fill(T*)` write the next slot in place. `fill` runs under the queue
  // lock, so it must only copy. Returns the number of dropped items (0 or 1).
  template <typename Fill>
  int Push(Fill&& fill) {
    int dropped = 0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (slots_ == nullptr) {
        return 0;
      }
      if (count_ == depth_) {
        head_ = (head_ + 1) % depth_;
        --count_;
        dropped = 1;
      }
      fill(&slots_[(head_ + count_) % depth_]);
      ++count_;
    }
    xSemaphoreGive(ready_);
    return dropped;
  }

  // Waits up to `timeout` ticks for an item. Returns false on timeout.
  bool Pop(T* out, TickType_t timeout) {
    if (out == nullptr || ready_ == nullptr) {
      return false;
    }
    TimeOut_t start;
    vTaskSetTimeOutState(&start);
    for (;;) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (count_ > 0) {
          memcpy(out, &slots_[head_], sizeof(T));
          head_ = (head_ + 1) % depth_;
          --count_;
          return true;
        }
      }
      // The semaphore may hold a stale token, so check the queue after each
      // wake-up and wait only for the remaining time.
      if (xTaskCheckForTimeOut(&start, &timeout) != pdFALSE) {
        return false;
      }
      xSemaphoreTake(ready_, timeout);
    }
  }

  void Clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    head_ = 0;
    count_ = 0;
  }

  int Size() {
    std::lock_guard<std::mutex> lock(mutex_);
    return count_;
  }

 private:
  std::mutex mutex_;
  SemaphoreHandle_t ready_ = nullptr;
  T* slots_ = nullptr;
  int depth_ = 0;
  int head_ = 0;
  int count_ = 0;
};

}  // namespace twin_a2dp_sink

#endif  // TWIN_A2DP_SINK_MAIN_AUDIO_IO_DROP_OLDEST_QUEUE_H_
