#include "damiao_motor_driver/socket_can.hpp"

#include <linux/can/error.h>
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <thread>
#include <utility>

namespace damiao_motor_driver
{

SocketCan::~SocketCan()
{
  close();
}

bool SocketCan::open(
  const CanChannel & channel, FrameHandler handler, ErrorHandler on_error, std::string & error)
{
  close();
  channel_ = channel;
  socket_fd_ = open_device(channel, error);
  if (socket_fd_ < 0) {
    return false;
  }
  handler_ = std::move(handler);
  on_error_ = std::move(on_error);
  running_.store(true);
  receiver_thread_ = std::thread(&SocketCan::receive_loop, this);
  return true;
}

void SocketCan::close()
{
  running_.store(false);
  if (receiver_thread_.joinable()) {
    receiver_thread_.join();
  }
  std::lock_guard<std::mutex> lock(send_mutex_);
  if (socket_fd_ >= 0) {
    ::close(socket_fd_);
    socket_fd_ = -1;
  }
  handler_ = nullptr;
  on_error_ = nullptr;
}

bool SocketCan::send(const can_frame & frame, std::string & error)
{
  std::lock_guard<std::mutex> lock(send_mutex_);
  if (!running_.load() || frame.can_dlc > CAN_MAX_DLEN) {
    error = "CAN socket unavailable or invalid motor payload";
    return false;
  }
  // Keep the motor protocol's 4/8-byte payload independent of the wire format.
  canfd_frame fd{};
  const void * data = &frame;
  size_t size = CAN_MTU;
  if (channel_.tx_fd) {
    fd.can_id = frame.can_id;
    fd.len = frame.can_dlc;
    fd.flags = channel_.brs ? CANFD_BRS : 0;
    std::copy_n(frame.data, fd.len, fd.data);
    data = &fd;
    size = CANFD_MTU;
  }

  constexpr int kAttempts = 4;
  for (int attempt = 0; attempt < kAttempts; ++attempt) {
    const ssize_t count = ::write(socket_fd_, data, size);
    if (count == static_cast<ssize_t>(size)) {
      return true;
    }
    const int write_errno = count < 0 ? errno : EIO;
    if ((write_errno != ENOBUFS && write_errno != EAGAIN) || attempt + 1 == kAttempts) {
      error = std::string("CAN write failed: ") + std::strerror(write_errno);
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}

void SocketCan::receive_loop()
{
  pollfd descriptor{socket_fd_, POLLIN, 0};
  while (running_.load()) {
    const int result = ::poll(&descriptor, 1, 100);
    if (!running_.load()) {
      return;
    }
    if (result == 0 || (result < 0 && errno == EINTR)) {
      continue;
    }
    if (result < 0 || (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL))) {
      on_error_("CAN interface disconnected or down");
      break;
    }
    // Both Linux layouts put can_id, len and data at the same offsets.
    canfd_frame wire{};
    const ssize_t count = ::read(socket_fd_, &wire, sizeof(wire));
    if (count < 0) {
      if (errno == EAGAIN || errno == EINTR) {
        continue;
      }
      on_error_(std::strerror(errno));
      break;
    }
    if (wire.can_id & CAN_ERR_FLAG) {
      if (wire.can_id & CAN_ERR_BUSOFF) {
        on_error_("BUS-OFF");
      }
      continue;
    }
    if ((count != CAN_MTU && !(channel_.fd && count == CANFD_MTU)) ||
      wire.len > CAN_MAX_DLEN)
    {
      continue;  // Never truncate a longer FD packet into a valid motor reply.
    }
    can_frame frame{};
    frame.can_id = wire.can_id;
    frame.can_dlc = wire.len;
    std::copy_n(wire.data, wire.len, frame.data);
    handler_(frame);
  }
  running_.store(false);
}

}  // namespace damiao_motor_driver
