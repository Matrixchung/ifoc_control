#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <type_traits>

namespace ifoc_control
{

inline std::size_t roundup_pow2(std::size_t value)
{
  if (value <= 1U) {
    return 1U;
  }

  --value;
  for (std::size_t shift = 1U; shift < sizeof(std::size_t) * 8U; shift <<= 1U) {
    value |= value >> shift;
  }
  return value + 1U;
}

template<typename T>
class ObjKFifo
{
  static_assert(std::is_trivially_copyable_v<T>, "ObjKFifo requires trivially copyable element types");

public:
  ObjKFifo() = default;

  explicit ObjKFifo(std::size_t size)
  {
    init(size);
  }

  void init(std::size_t size)
  {
    if (size == 0U) {
      buffer_.reset();
      size_ = 0U;
      mask_ = 0U;
      in_.store(0U, std::memory_order_relaxed);
      out_.store(0U, std::memory_order_relaxed);
      return;
    }

    size_ = roundup_pow2(size);
    mask_ = size_ - 1U;
    buffer_ = std::make_unique<T[]>(size_);
    in_.store(0U, std::memory_order_relaxed);
    out_.store(0U, std::memory_order_relaxed);
  }

  std::size_t put(const T * data, std::size_t len)
  {
    if (buffer_ == nullptr || size_ == 0U || data == nullptr || len == 0U) {
      return 0U;
    }

    const std::size_t in = in_.load(std::memory_order_relaxed);
    const std::size_t out = out_.load(std::memory_order_acquire);
    len = std::min(len, size_ - (in - out));
    if (len == 0U) {
      return 0U;
    }

    const std::size_t first = std::min(len, size_ - (in & mask_));
    std::memcpy(buffer_.get() + (in & mask_), data, first * sizeof(T));
    std::memcpy(buffer_.get(), data + first, (len - first) * sizeof(T));
    in_.store(in + len, std::memory_order_release);
    return len;
  }

  std::size_t peek(T * data, std::size_t len) const
  {
    if (buffer_ == nullptr || size_ == 0U || data == nullptr || len == 0U) {
      return 0U;
    }

    const std::size_t out = out_.load(std::memory_order_relaxed);
    const std::size_t in = in_.load(std::memory_order_acquire);
    len = std::min(len, in - out);
    if (len == 0U) {
      return 0U;
    }

    const std::size_t first = std::min(len, size_ - (out & mask_));
    std::memcpy(data, buffer_.get() + (out & mask_), first * sizeof(T));
    std::memcpy(data + first, buffer_.get(), (len - first) * sizeof(T));
    return len;
  }

  std::size_t get(T * data, std::size_t len)
  {
    len = peek(data, len);
    if (len != 0U) {
      const std::size_t out = out_.load(std::memory_order_relaxed);
      out_.store(out + len, std::memory_order_release);
    }
    return len;
  }

  void wipe_n(std::size_t len)
  {
    const std::size_t out = out_.load(std::memory_order_relaxed);
    const std::size_t in = in_.load(std::memory_order_acquire);
    len = std::min(len, in - out);
    if (len != 0U) {
      out_.store(out + len, std::memory_order_release);
    }
  }

  [[nodiscard]] std::size_t used() const
  {
    return in_.load(std::memory_order_acquire) - out_.load(std::memory_order_acquire);
  }

  [[nodiscard]] std::size_t available() const
  {
    return size_ - used();
  }

  // Not safe to call concurrently with put/get.
  void flush()
  {
    in_.store(0U, std::memory_order_relaxed);
    out_.store(0U, std::memory_order_relaxed);
  }

private:
  std::size_t size_ {0U};
  std::size_t mask_ {0U};
  std::unique_ptr<T[]> buffer_ {};
  std::atomic<std::size_t> in_ {0U};
  std::atomic<std::size_t> out_ {0U};
};

}  // namespace ifoc_control
