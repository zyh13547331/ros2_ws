#ifndef CERBERUS_VISION__BOUNDED_QUEUE_HPP_
#define CERBERUS_VISION__BOUNDED_QUEUE_HPP_

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <mutex>
#include <utility>

namespace cerberus_vision_cpp
{
// 固定容量的线程安全队列；满时丢最旧项，优先保持实时性而非积压延迟。
template<typename T>
class BoundedQueue
{
public:
  // 设置最大缓存项数；建议小容量用于实时图像流水线。
  explicit BoundedQueue(size_t capacity)
  : capacity_(capacity)
  {
  }

  // 入队；队列关闭后返回 false，满队列时先淘汰最旧项。
  bool push(T value)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (closed_) {
      return false;
    }
    if (queue_.size() >= capacity_) {
      queue_.pop_front();
    }
    queue_.push_back(std::move(value));
    condition_.notify_one();
    return true;
  }

  // 等待并取出一项；队列关闭且为空时返回 false。
  bool pop(T & value)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    condition_.wait(lock, [this]() {return closed_ || !queue_.empty();});
    if (queue_.empty()) {
      return false;
    }
    value = std::move(queue_.front());
    queue_.pop_front();
    return true;
  }

  // 关闭队列、丢弃尚未处理的缓存并唤醒等待线程。
  void close()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closed_ = true;
    queue_.clear();
    condition_.notify_all();
  }

private:
  const size_t capacity_;
  std::deque<T> queue_;
  std::mutex mutex_;
  std::condition_variable condition_;
  bool closed_{false};
};
}  // namespace cerberus_vision_cpp

#endif  // CERBERUS_VISION__BOUNDED_QUEUE_HPP_
