#pragma once

#include <cstddef>
#include <type_traits>

// 借用固定长度数组。调用者保证数组寿命和互斥，满时保留已有元素。
template <typename T> class RingQueue final {
  static_assert(std::is_nothrow_copy_assignable_v<T>);

public:
  template <std::size_t N>
  explicit constexpr RingQueue(T (&storage)[N]) noexcept
      : storage_(storage), capacity_(N) {}
  RingQueue(const RingQueue &) = delete;
  RingQueue &operator=(const RingQueue &) = delete;

  void Clear() noexcept { head_ = count_ = 0; }

  [[nodiscard]] bool Push(const T &value) noexcept {
    if (count_ == capacity_)
      return false;
    auto tail = head_ + count_;
    if (tail >= capacity_)
      tail -= capacity_;
    storage_[tail] = value;
    ++count_;
    return true;
  }

  [[nodiscard]] bool Pop(T &value) noexcept {
    if (!count_)
      return false;
    value = storage_[head_];
    if (++head_ == capacity_)
      head_ = 0;
    --count_;
    return true;
  }

private:
  T *const storage_;
  const std::size_t capacity_;
  std::size_t head_{}, count_{};
};
