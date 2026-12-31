// Host-side FreeRTOS API shim — synchronous fakes for queues / semaphores
// suitable for unit-testing the protocol layer of BlindsESP. Tasks are NOT
// spawned; tests drive xQueueReceive consumers by hand.
#pragma once

#include <algorithm>
#include <cstdint>
#include <cstddef>
#include <deque>
#include <functional>
#include <vector>

using TickType_t       = uint32_t;
using BaseType_t       = int;
using UBaseType_t      = unsigned int;
using StackType_t      = uint8_t;
using TaskHandle_t     = void*;
using TimerHandle_t    = void*;

constexpr TickType_t portMAX_DELAY      = 0xFFFFFFFFu;
constexpr BaseType_t pdTRUE             = 1;
constexpr BaseType_t pdFALSE            = 0;
constexpr BaseType_t pdPASS             = 1;
constexpr BaseType_t pdFAIL             = 0;

// The node builds at 100 Hz; the shim's pdMS_TO_TICKS is 1:1 with ms, so this
// is only what production READS (the ModeTest report carries it so a timing
// number can never be read without knowing the tick it was taken on), not what
// the shim schedules on.
#ifndef configTICK_RATE_HZ
#define configTICK_RATE_HZ 100
#endif

inline TickType_t pdMS_TO_TICKS(uint32_t ms) { return ms; }
inline TickType_t portTICK_PERIOD_MS_VAL()    { return 1; }
#define portTICK_PERIOD_MS portTICK_PERIOD_MS_VAL()

// Spinlock (no-op on host).
struct portMUX_TYPE { int unused{0}; };
#define portMUX_INITIALIZER_UNLOCKED {0}
inline void portENTER_CRITICAL(portMUX_TYPE*)      {}
inline void portEXIT_CRITICAL(portMUX_TYPE*)       {}
inline void portENTER_CRITICAL(portMUX_TYPE& mux)  { (void)mux; }
inline void portEXIT_CRITICAL(portMUX_TYPE& mux)   { (void)mux; }
// Lets a test look at the caller's state (its priority) where it would block.
inline std::function<void()> proto_sim_on_block;
// A test that needs delays to take time sets these (none by default).
inline std::function<void(TickType_t)> proto_sim_on_delay;
inline std::function<void(TickType_t)> proto_sim_on_delay_until;   // the wake tick
inline void vTaskDelay(TickType_t ticks) {
    if (proto_sim_on_delay) proto_sim_on_delay(ticks);
    if (proto_sim_on_block) proto_sim_on_block();
}
// Absolute-deadline delay. The host has no scheduler to block on, so this
// only advances the caller's wake-time bookkeeping, which is what the
// tracker's burst loop reads back.
inline void vTaskDelayUntil(TickType_t* prev_wake, TickType_t increment) {
    if (prev_wake) *prev_wake += increment;
    if (prev_wake && proto_sim_on_delay_until) proto_sim_on_delay_until(*prev_wake);
}

// Queue — back-store is std::deque<std::vector<uint8_t>>. Items are
// item_size bytes; opaque to the producer/consumer.
struct QueueDef {
    size_t   item_size{0};
    size_t   capacity{0};
    std::deque<std::vector<uint8_t>> items;
};
using QueueHandle_t = QueueDef*;

inline QueueHandle_t xQueueCreate(UBaseType_t capacity, UBaseType_t item_size) {
    auto* q = new QueueDef();
    q->item_size = item_size;
    q->capacity  = capacity;
    return q;
}
inline BaseType_t xQueueSend(QueueHandle_t q, const void* item, TickType_t /*wait*/) {
    if (!q) return pdFALSE;
    if (q->items.size() >= q->capacity) return pdFALSE;
    std::vector<uint8_t> blob(q->item_size);
    if (item) std::copy_n(static_cast<const uint8_t*>(item), q->item_size, blob.begin());
    q->items.push_back(std::move(blob));
    return pdTRUE;
}
inline BaseType_t xQueueSendToFront(QueueHandle_t q, const void* item, TickType_t /*wait*/) {
    if (!q) return pdFALSE;
    if (q->items.size() >= q->capacity) return pdFALSE;
    std::vector<uint8_t> blob(q->item_size);
    if (item) std::copy_n(static_cast<const uint8_t*>(item), q->item_size, blob.begin());
    q->items.push_front(std::move(blob));
    return pdTRUE;
}
inline BaseType_t xQueueReceive(QueueHandle_t q, void* out, TickType_t /*wait*/) {
    if (!q || q->items.empty()) return pdFALSE;
    auto blob = std::move(q->items.front());
    q->items.pop_front();
    if (out) std::copy_n(blob.begin(), q->item_size, static_cast<uint8_t*>(out));
    return pdTRUE;
}
// Peek without removing. The host has no blocking, so a wait argument is
// ignored exactly as it is for xQueueReceive: a test that wants an item there
// puts it there first.
inline BaseType_t xQueuePeek(QueueHandle_t q, void* out, TickType_t /*wait*/) {
    if (proto_sim_on_block) proto_sim_on_block();
    if (!q || q->items.empty()) return pdFALSE;
    if (out) std::copy_n(q->items.front().begin(), q->item_size,
                         static_cast<uint8_t*>(out));
    return pdTRUE;
}
inline UBaseType_t uxQueueMessagesWaiting(QueueHandle_t q) {
    return q ? static_cast<UBaseType_t>(q->items.size()) : 0;
}
// Drop everything queued. The REAL LoraInterface.cpp resets the CAD queue
// before starting a CAD, so a stale "channel free" from a timed-out earlier CAD
// cannot be consumed as this one's answer — which is precisely the answer that
// makes the node transmit into a running burst. It therefore has to drain for
// real rather than return success.
inline BaseType_t xQueueReset(QueueHandle_t q) {
    if (q == nullptr) return pdFALSE;
    q->items.clear();
    return pdTRUE;
}

inline void vQueueDelete(QueueHandle_t q) { delete q; }
inline void vQueueAddToRegistry(QueueHandle_t, const char*) {}

// Semaphore — degenerate (always succeeds).
using SemaphoreHandle_t = void*;
inline SemaphoreHandle_t xSemaphoreCreateMutex()          { return (SemaphoreHandle_t)(uintptr_t)1; }
// The radio mutex and the two window semaphores are binary, and the REAL
// LoraInterface.cpp creates them. xSemaphoreTake below always succeeds, so
// nothing here models contention — what the tests assert is the SEQUENCE the
// file drives the radio through, not scheduling.
// A test that needs contention (who owns the radio) names the one semaphore to
// model as binary: a take of it while taken fails, after the wait has passed (one
// thread: nobody could give it while the caller waited). All others always succeed.
struct ProtoSimSemaphores {
    SemaphoreHandle_t modelled = nullptr;
    bool full[64] = {};
    unsigned created = 0;
};
inline ProtoSimSemaphores &protoSimSem() { static ProtoSimSemaphores s; return s; }
inline SemaphoreHandle_t xSemaphoreCreateBinary() {
    const unsigned n = protoSimSem().created++ % 62 + 2;   // 1 is every mutex
    protoSimSem().full[n] = false;
    return (SemaphoreHandle_t)(uintptr_t) n;
}
inline BaseType_t xSemaphoreGiveFromISR(SemaphoreHandle_t, BaseType_t *) { return pdTRUE; }

// A yield request from an ISR. Nothing to yield to here — the harness has one
// thread — but the macro has to exist, and it must not be a no-op that hides a
// missing argument.
// Variadic because ESP-IDF's own form takes either zero arguments or a
// higher-priority-task-woken flag, and the node uses both spellings.
#define portYIELD_FROM_ISR(...) do { } while (0)
extern "C" void proto_sim_timer_advance_us(int64_t delta_us);
inline BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t wait) {
    bool &full = protoSimSem().full[(uintptr_t) s % 64];
    if (protoSimSem().modelled == s && !full) {
        proto_sim_timer_advance_us((int64_t) wait * portTICK_PERIOD_MS * 1000);   // it waited
        return pdFALSE;
    }
    full = false;
    return pdTRUE;
}
inline BaseType_t xSemaphoreGive(SemaphoreHandle_t s) { protoSimSem().full[(uintptr_t) s % 64] = true; return pdTRUE; }

// Task notification — no-op.
inline BaseType_t xTaskNotifyGive(TaskHandle_t) { return pdTRUE; }
inline void vTaskNotifyGiveFromISR(TaskHandle_t, BaseType_t *w) { if (w) *w = pdFALSE; }
inline uint32_t ulTaskNotifyTake(BaseType_t, TickType_t) { return 0; }
inline TickType_t xTaskGetTickCount() { return 0; }

// Task creation — degenerate (we don't run task loops).
inline BaseType_t xTaskCreate(void(*)(void*), const char*, uint32_t,
                              void*, UBaseType_t, TaskHandle_t*) { return pdPASS; }
inline void vTaskDelete(TaskHandle_t) {}
// Stack high-water readout (the hub tracker's StackWatch): no real stacks here.
inline UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t) { return 0; }
// The running task's priority, so a test can see it raised around an instant.
inline UBaseType_t proto_sim_task_priority = 1;
inline UBaseType_t uxTaskPriorityGet(TaskHandle_t) { return proto_sim_task_priority; }
inline void vTaskPrioritySet(TaskHandle_t, UBaseType_t p) { proto_sim_task_priority = p; }
inline TaskHandle_t xTaskGetHandle(const char *) { return nullptr; }
// ESP-IDF extension. Like xTaskCreate above it reports success without
// spawning anything: tests drive the task bodies directly.
inline BaseType_t xTaskCreatePinnedToCore(void(*)(void*), const char*, uint32_t,
                                          void*, UBaseType_t, TaskHandle_t*,
                                          BaseType_t) { return pdPASS; }
