#pragma once
#include <cstdint>

// 同向连续的正交计数事件，时间单位为参考时钟 tick。
// has_edge 时首末时刻有效，首末不同时 previous_ticks 有效。
struct EncoderEdgeRun {
  std::uint64_t first_ticks{}, previous_ticks{}, last_ticks{};
  std::uint32_t periods{}, faults{};
  bool has_edge{}, down{};
};
struct EncoderSample {
  std::int64_t count{}; // 与 GetAbsoluteCount 同一基准
  EncoderEdgeRun edges{};
  std::uint64_t now_ticks{};
  std::uint32_t clock_hz{}; // 未选择计时时为 0
};
