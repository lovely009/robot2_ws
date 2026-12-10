#include "clock_health.h"
#include <cassert>
#include <cstdint>

static void test_sync_expiry_30000ms() {
  clock_health_t clock{};
  clock_health_init(&clock);
  assert(!clock_health_valid(&clock, 0));
  clock_health_update(&clock, 100, true, 1000100000000ULL);
  assert(clock_health_valid(&clock, 30100));
  assert(!clock_health_valid(&clock, 30101));
  uint64_t epoch = 99;
  assert(!clock_health_map_sample(&clock, 30101, 30101, &epoch));
  assert(epoch == 0);
}
static void test_jump_requires_second_stable_sync() {
  clock_health_t clock{};
  clock_health_init(&clock);
  clock_health_update(&clock, 0, true, 1000000000000ULL);
  // Single outlier jump preserves existing valid anchor (H6).
  clock_health_update(&clock, 10000, true, 1000021000000ULL + 10000000000ULL);
  assert(clock_health_valid(&clock, 10000));
  assert(clock.jump_suspects == 1);
  // Second consecutive jump switches anchor and marks unstable until confirmed.
  clock_health_update(&clock, 10020, true, 1000021000000ULL + 10020000000ULL);
  assert(!clock_health_valid(&clock, 10020));
  assert(clock.jump_suspects == 0);
  clock_health_update(&clock, 20000, false, 0ULL);
  assert(!clock_health_valid(&clock, 20000));
  clock_health_update(&clock, 20001, true, 1000022000000ULL + 20001000000ULL);
  assert(clock_health_valid(&clock, 20001));
}
static void test_tick_wrap() {
  clock_health_t clock{};
  clock_health_init(&clock);
  constexpr uint32_t start = UINT32_MAX - 9;
  constexpr uint64_t epoch = 1700000000000000000ULL;
  clock_health_update(&clock, start, true, epoch);
  uint64_t mapped = 0;
  assert(clock_health_map_sample(&clock, 5, 10, &mapped));
  assert(mapped == epoch + 15000000ULL);
  // 回绕后成功同步仍是相同映射，不应被判为 49 天跳变。
  clock_health_update(&clock, 10, true, epoch + 20000000ULL);
  assert(clock_health_valid(&clock, 10));
}
static void test_failed_sync_keeps_invalid() {
  clock_health_t clock{};
  clock_health_init(&clock);
  clock_health_update(&clock, 1, false, 1000001000000ULL);
  assert(!clock_health_valid(&clock, 1));
  assert(clock.failures == 1);
  clock_health_update(&clock, 2, true, 1000002000000ULL);
  clock_health_update(&clock, 3, false, 0ULL);
  assert(clock_health_valid(&clock, 3));
}
static void test_non_positive_offset_without_rtc() {
  clock_health_t clock{};
  clock_health_init(&clock);
  // P1 #7: 主机无 RTC 时 epoch_ns 可小于 now_ms * 1e6（offset_ns <= 0）。
  clock_health_update(&clock, 5000U, true, 1000000000ULL);
  assert(clock_health_valid(&clock, 5000U));
  assert(clock.offset_ns < 0);
  uint64_t mapped = 0;
  assert(clock_health_map_sample(&clock, 4500U, 5000U, &mapped));
  assert(mapped == 500000000ULL);
}
static void test_single_outlier_resets_on_normal_sync() {
  clock_health_t clock{};
  clock_health_init(&clock);
  clock_health_update(&clock, 100U, true, 1000100000000ULL);
  clock_health_update(&clock, 200U, true, 1000250000000ULL); // +50ms outlier
  assert(clock_health_valid(&clock, 200U));
  assert(clock.jump_suspects == 1U);
  clock_health_update(&clock, 220U, true, 1000220000000ULL); // back to normal
  assert(clock_health_valid(&clock, 220U));
  assert(clock.jump_suspects == 0U);
}

int main() {
  test_sync_expiry_30000ms();
  test_jump_requires_second_stable_sync();
  test_tick_wrap();
  test_failed_sync_keeps_invalid();
  test_non_positive_offset_without_rtc();
  test_single_outlier_resets_on_normal_sync();
}
