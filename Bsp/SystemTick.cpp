#include "SystemTick.h"
#include <atomic>

namespace {
std::atomic<uint32_t> milliseconds{0};
static_assert(decltype(milliseconds)::is_always_lock_free);
} // namespace

uint32_t GetMilliseconds(void) {
  return milliseconds.load(std::memory_order_relaxed);
}

void OnSysTick(void) { milliseconds.fetch_add(1, std::memory_order_relaxed); }
