#include "damiao_motor_driver/socket_can.hpp"

#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <net/if_arp.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace damiao_motor_driver
{

int SocketCan::open_device(const CanChannel & channel, std::string & error)
{
  if (channel.name.empty() || channel.name.size() >= IFNAMSIZ ||
    (channel.tx_fd && !channel.fd) || (channel.brs && !channel.tx_fd))
  {
    error = "invalid CAN interface name or frame settings";
    return -1;
  }

  const int socket_fd = ::socket(PF_CAN, SOCK_RAW | SOCK_CLOEXEC | SOCK_NONBLOCK, CAN_RAW);
  const auto fail = [socket_fd, &error](const std::string & reason) {
      error = reason;
      if (socket_fd >= 0) {
        ::close(socket_fd);
      }
      return -1;
    };
  if (socket_fd < 0) {
    return fail(std::string("socket(PF_CAN): ") + std::strerror(errno));
  }

  ifreq request{};
  std::strncpy(request.ifr_name, channel.name.c_str(), IFNAMSIZ - 1U);
  if (::ioctl(socket_fd, SIOCGIFINDEX, &request) < 0) {
    return fail(std::string("cannot find interface: ") + std::strerror(errno));
  }
  sockaddr_can address{};
  address.can_family = AF_CAN;
  address.can_ifindex = request.ifr_ifindex;
  if (::ioctl(socket_fd, SIOCGIFHWADDR, &request) < 0 ||
    request.ifr_hwaddr.sa_family != ARPHRD_CAN)
  {
    return fail("not a CAN device");
  }
  if (::ioctl(socket_fd, SIOCGIFFLAGS, &request) < 0 || !(request.ifr_flags & IFF_UP)) {
    return fail("interface is down");
  }
  if (channel.fd) {
    if (::ioctl(socket_fd, SIOCGIFMTU, &request) < 0 || request.ifr_mtu < int(CANFD_MTU)) {
      return fail("CAN FD requested but not enabled on interface");
    }
    const int enabled = 1;
    if (::setsockopt(
        socket_fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES, &enabled, sizeof(enabled)) < 0)
    {
      return fail(std::string("CAN_RAW_FD_FRAMES: ") + std::strerror(errno));
    }
  }
  const can_err_mask_t errors = CAN_ERR_BUSOFF;
  if (::setsockopt(socket_fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errors, sizeof(errors)) < 0 ||
    ::bind(socket_fd, reinterpret_cast<sockaddr *>(&address), sizeof(address)) < 0)
  {
    return fail(std::string("CAN socket setup: ") + std::strerror(errno));
  }

  return socket_fd;
}

}  // namespace damiao_motor_driver
