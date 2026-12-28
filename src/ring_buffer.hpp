// SPDX-License-Identifier: Apache-2.0
#ifndef RING_BUFFER_HPP_
#define RING_BUFFER_HPP_

#include <cstddef>
#include <vector>

namespace pico_lsm6ds3_ros2
{

/// The deque of the sliding windows. std::deque allocates and frees a block every few elements
/// as a window slides; this one only allocates when it grows, so a full window costs no heap.
template <typename T>
class RingBuffer
{
public:
  bool empty() const { return size_ == 0; }
  std::size_t size() const { return size_; }
  void clear() { head_ = size_ = 0; }

  /// Element i, counted from the front (the oldest).
  const T & operator[](std::size_t i) const { return data_[(head_ + i) & (data_.size() - 1)]; }
  const T & front() const { return (*this)[0]; }
  const T & back() const { return (*this)[size_ - 1]; }

  void push_back(const T & value)
  {
    if (size_ == data_.size()) {
      grow();
    }
    data_[(head_ + size_) & (data_.size() - 1)] = value;
    ++size_;
  }

  void pop_back() { --size_; }

  void pop_front()
  {
    head_ = (head_ + 1) & (data_.size() - 1);
    --size_;
  }

private:
  void grow()
  {
    std::vector<T> larger(data_.size() * 2);
    for (std::size_t i = 0; i < size_; ++i) {
      larger[i] = (*this)[i];
    }
    data_.swap(larger);
    head_ = 0;
  }

  std::vector<T> data_ = std::vector<T>(16);  // the size stays a power of two
  std::size_t head_ = 0;
  std::size_t size_ = 0;
};

}  // namespace pico_lsm6ds3_ros2

#endif  // RING_BUFFER_HPP_
