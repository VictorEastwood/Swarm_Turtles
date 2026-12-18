#include "micovio_driver/serial_port.hpp"
#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>

namespace micovio_driver
{
namespace
{
speed_t baud_flag(int baud)
{
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::invalid_argument("unsupported baud_rate (115200/230400/460800/921600)");
  }
}
}  // namespace

SerialPort::~SerialPort() {close();}
void SerialPort::close()
{
  if (fd_ >= 0) {::close(fd_); fd_ = -1;}
}
void SerialPort::open(const std::string & path, int baud)
{
  const auto speed = baud_flag(baud);
  close();
  fd_ = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {throw std::runtime_error("open " + path + ": " + std::strerror(errno));}
  try {
    if (ioctl(fd_, TIOCEXCL) < 0) {throw std::runtime_error("cannot exclusively lock serial port");}
    termios settings{};
    if (tcgetattr(fd_, &settings) < 0) {throw std::runtime_error("tcgetattr failed");}
    cfmakeraw(&settings);
    settings.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    settings.c_cflag |= CS8 | CLOCAL | CREAD;
    settings.c_cc[VMIN] = 0;
    settings.c_cc[VTIME] = 0;
    if (cfsetispeed(&settings, speed) < 0 || cfsetospeed(&settings, speed) < 0 ||
      tcsetattr(fd_, TCSANOW, &settings) < 0)
    {throw std::runtime_error("cannot configure serial baud/8N1");}
    // No tcflush: opening/configuring must not discard already received bytes.
  } catch (...) {
    close(); throw;
  }
}
}  // namespace micovio_driver
