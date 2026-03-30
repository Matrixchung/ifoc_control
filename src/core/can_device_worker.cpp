#include "ifoc_control/core/can_device_worker.hpp"

#include <utility>
#include <vector>

namespace ifoc_control
{

namespace
{

constexpr std::size_t kReceiveQueueMaxSize = 512;
constexpr std::size_t kReceiveReadBatchSize = 256;
constexpr std::size_t kTransmitQueueMaxSize = 512;
constexpr std::size_t kTransmitWriteBatchSize = 64;
constexpr auto kTransmitIdleSleep = std::chrono::microseconds(10);

}  // namespace

CANDeviceWorker::CANDeviceWorker(
  std::unique_ptr<ICANDevice> device,
  std::chrono::milliseconds read_timeout,
  std::chrono::milliseconds write_timeout)
: device_(std::move(device)),
  read_timeout_(read_timeout),
  write_timeout_(write_timeout)
{
  receive_queue_.init(kReceiveQueueMaxSize);
  transmit_queue_.init(kTransmitQueueMaxSize);
}

CANDeviceWorker::~CANDeviceWorker()
{
  stop();
}

void CANDeviceWorker::start()
{
  if (running_.exchange(true)) {
    return;
  }

  read_thread_ = std::thread([this]() { read_loop(); });
  write_thread_ = std::thread([this]() { write_loop(); });
}

void CANDeviceWorker::stop()
{
  if (!running_.exchange(false)) {
    return;
  }

  {
    if (device_ != nullptr) {
      device_->shutdown();
    }
  }

  if (read_thread_.joinable()) {
    read_thread_.join();
  }

  if (write_thread_.joinable()) {
    write_thread_.join();
  }
}

bool CANDeviceWorker::try_pop_received_frame(CANFrame & frame)
{
  return receive_queue_.get(&frame, 1U) == 1U;
}

void CANDeviceWorker::enqueue_transmit_frame(const CANFrame & frame)
{
  static_cast<void>(transmit_queue_.put(&frame, 1U));
}

bool CANDeviceWorker::is_running() const
{
  return running_.load();
}

std::string CANDeviceWorker::get_last_error() const
{
  return last_error_;
}

const ICANDevice * CANDeviceWorker::get_device() const
{
  return device_.get();
}

void CANDeviceWorker::read_loop()
{
  std::vector<CANFrame> frames;
  frames.reserve(kReceiveReadBatchSize);

  while (running_.load()) {
    bool read_success = false;
    {
      if (device_ != nullptr) {
        read_success = device_->read_batch(frames, kReceiveReadBatchSize, read_timeout_);
        if (!read_success && !device_->get_last_error().empty()) {
          set_last_error(device_->get_last_error());
        }
      }
    }

    if (read_success) {
      static_cast<void>(receive_queue_.put(frames.data(), frames.size()));
    }
  }
}

void CANDeviceWorker::write_loop()
{
  std::vector<CANFrame> pending_frames;
  pending_frames.reserve(kTransmitWriteBatchSize);

  while (running_.load()) {
    if (pending_frames.empty()) {
      pending_frames.resize(kTransmitWriteBatchSize);
      const std::size_t dequeued_count = transmit_queue_.get(
        pending_frames.data(),
        kTransmitWriteBatchSize);
      if (dequeued_count == 0U) {
        pending_frames.clear();
        std::this_thread::sleep_for(kTransmitIdleSleep);
        continue;
      }
      pending_frames.resize(dequeued_count);
    }

    if (device_ == nullptr) {
      std::this_thread::sleep_for(kTransmitIdleSleep);
      continue;
    }

    const std::size_t sent_count = device_->write_batch(pending_frames, write_timeout_);
    if (sent_count > 0U) {
      pending_frames.erase(
        pending_frames.begin(),
        pending_frames.begin() + static_cast<std::vector<CANFrame>::difference_type>(sent_count));
      continue;
    }

    if (!device_->get_last_error().empty()) {
      set_last_error(device_->get_last_error());
    }
    std::this_thread::sleep_for(kTransmitIdleSleep);
  }
}

void CANDeviceWorker::set_last_error(const std::string & error_message)
{
  last_error_ = error_message;
}

}  // namespace ifoc_control
