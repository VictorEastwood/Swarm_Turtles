#pragma once

#include <linux/can.h>

#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

namespace damiao_motor_driver
{

struct CanChannel
{
  std::string name;
  bool fd{false};
  bool tx_fd{false};
  bool brs{false};
  int bitrate{1000000};
  int dbitrate{0};
  int restart_ms{100};
};

class SocketCan
{
public:
  using FrameHandler = std::function<void (const can_frame &)>;
  using ErrorHandler = std::function<void (const std::string &)>;

  SocketCan() = default;
  ~SocketCan();

  SocketCan(const SocketCan &) = delete;
  SocketCan & operator=(const SocketCan &) = delete;

  bool open(
    const CanChannel & channel, FrameHandler handler, ErrorHandler on_error,
    std::string & error);
  void close();
  bool send(const can_frame & frame, std::string & error);

private:
  static int open_device(const CanChannel & channel, std::string & error);
  void receive_loop();

  CanChannel channel_;
  int socket_fd_{-1};
  std::atomic_bool running_{false};
  std::thread receiver_thread_;
  FrameHandler handler_;
  ErrorHandler on_error_;
  std::mutex send_mutex_;
};

}  // namespace damiao_motor_driver
