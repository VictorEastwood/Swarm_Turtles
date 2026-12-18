#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

namespace micovio_driver
{
class SerialPort
{
public:
  ~SerialPort();
  SerialPort() = default;
  SerialPort(const SerialPort &) = delete;
  SerialPort & operator=(const SerialPort &) = delete;
  void open(const std::string & path, int baud);
  void close();
  // Nonblocking descriptor; caller polls and drains until EAGAIN.
  int fd() const {return fd_;}
private:
  int fd_{-1};
};
}  // namespace micovio_driver
