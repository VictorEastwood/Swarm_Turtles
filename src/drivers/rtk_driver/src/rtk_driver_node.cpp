#include <fcntl.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

#include <px4_msgs/msg/sensor_gps.hpp>
#include <rclcpp/rclcpp.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <deque>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>

namespace
{
using Gps = px4_msgs::msg::SensorGps;
using View = std::string_view;
using Fields = std::array<View, 20>;
using namespace std::chrono_literals;
constexpr double kRad = 3.14159265358979323846 / 180.0;
constexpr int64_t kSecond = 1000000;
constexpr int64_t kDay = 86400 * kSecond;
constexpr int64_t kPairTimeoutUs = 80000;

int64_t now_us()
{
  return std::chrono::duration_cast<std::chrono::microseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

speed_t baud_flag(int baud)
{
  switch (baud) {
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: throw std::invalid_argument("Unsupported baud_rate");
  }
}

// Verify the XOR over the payload between '$' and '*'. Preserve empty fields.
bool decode(View line, Fields & fields)
{
  if (line.size() < 10 || line.front() != '$' || line[line.size() - 3] != '*') {
    return false;
  }
  unsigned expected{};
  const char * end = line.data() + line.size();
  const auto result = std::from_chars(end - 2, end, expected, 16);
  line = line.substr(1, line.size() - 4);
  unsigned checksum = 0;
  for (unsigned char c : line) {
    checksum ^= c;
  }
  if (result.ec != std::errc{} || result.ptr != end || checksum != expected) {
    return false;
  }
  for (auto & field : fields) {
    const auto comma = line.find(',');
    field = line.substr(0, comma);
    if (comma == View::npos) {break;}
    line.remove_prefix(comma + 1);
  }
  return fields[0].size() == 5 && fields[0][0] == 'G';
}

double number(View field, double minimum = -1e9, double maximum = 1e9)
{
  if (field.empty()) {return NAN;}
  double value{};
  const char * end = field.data() + field.size();
  const auto result = std::from_chars(field.data(), end, value, std::chars_format::fixed);
  if (result.ec != std::errc{} || result.ptr != end || !(value >= minimum && value <= maximum)) {
    return NAN;
  }
  return value;
}

int digits(View field)
{
  if (field.empty() || field.size() > 6 || field.find_first_not_of("0123456789") != View::npos) {
    return -1;
  }
  int value = 0;
  for (char c : field) {
    value = value * 10 + c - '0';
  }
  return value;
}

// UTC time of day in integer microseconds, independent of fractional digit count.
int64_t utc_key(View utc)
{
  const int hms = digits(utc.substr(0, 6));
  const int h = hms / 10000, m = hms / 100 % 100, s = hms % 100;
  if (utc.size() < 6 || hms < 0 || h > 23 || m > 59 || s > 59) {return -1;}
  int fraction = 0;
  if (utc.size() > 6) {
    fraction = digits(utc.substr(7));
    if (utc[6] != '.' || fraction < 0) {return -1;}
    for (size_t i = utc.size(); i < 13; ++i) {
      fraction *= 10;
    }
  }
  return (h * 3600 + m * 60 + s) * kSecond + fraction;
}

uint64_t unix_us(View date, int64_t utc)
{
  const int dmy = digits(date);
  if (date.size() != 6 || dmy < 0) {return 0;}
  std::tm day{};
  day.tm_mday = dmy / 10000;
  day.tm_mon = dmy / 100 % 100 - 1;
  day.tm_year = dmy % 100 + (dmy % 100 >= 80 ? 0 : 100);
  const auto original = day;
  const auto midnight = timegm(&day);
  if (midnight < 0 || day.tm_mon != original.tm_mon || day.tm_mday != original.tm_mday ||
    day.tm_year != original.tm_year)
  {return 0;}
  return midnight * kSecond + utc;
}

double coordinate(View field, View hemisphere, bool latitude)
{
  const double raw = number(field, 0);
  const double degrees = std::floor(raw / 100);
  const double minutes = raw - 100 * degrees;
  const double value = degrees + minutes / 60;
  if (minutes >= 60 || value > (latitude ? 90 : 180)) {return NAN;}
  if (hemisphere == (latitude ? "N" : "E")) {return value;}
  if (hemisphere == (latitude ? "S" : "W")) {return -value;}
  return NAN;
}

uint8_t fix_type(int quality)
{
  switch (quality) {
    case 1: return Gps::FIX_TYPE_3D;
    case 2:
    case 9: return Gps::FIX_TYPE_RTCM_CODE_DIFFERENTIAL;
    case 4: return Gps::FIX_TYPE_RTK_FIXED;
    case 5: return Gps::FIX_TYPE_RTK_FLOAT;
    case 6: return Gps::FIX_TYPE_EXTRAPOLATED;
    default: return 0;
  }
}

struct Epoch
{
  Epoch(int64_t key, int64_t received)
  : utc(key), first_us(received)
  {
    gps.heading = gps.heading_accuracy = NAN;
    gps.vel_m_s = gps.vel_n_m_s = gps.vel_e_m_s = gps.vel_d_m_s = gps.cog_rad = NAN;
    gps.s_variance_m_s = gps.c_variance_rad = NAN;
    gps.eph = gps.epv = gps.vdop = NAN;
  }

  void gga(const Fields & f, int64_t received)
  {
    const int quality = digits(f[6]);
    if (quality < 0 || quality > 9) {return;}
    gps.latitude_deg = coordinate(f[2], f[3], true);
    gps.longitude_deg = coordinate(f[4], f[5], false);
    gps.fix_type = fix_type(quality);
    if (gps.fix_type && (!std::isfinite(gps.latitude_deg) || !std::isfinite(gps.longitude_deg))) {
      gps.fix_type = 0;
    }
    const int count = digits(f[7]);
    gps.satellites_used = count >= 0 && count <= 255 ? count : 0;
    gps.hdop = number(f[8], 0);
    gps.altitude_msl_m = f[10] == "M" ? number(f[9]) : NAN;
    gps.altitude_ellipsoid_m = gps.altitude_msl_m + (f[12] == "M" ? number(f[11]) : NAN);
    gps.timestamp_sample = received;
  }

  void rmc(const Fields & f)
  {
    have_rmc = true;
    if (f[2] != "A") {return;}
    gps.time_utc_usec = unix_us(f[9], utc);
    gps.vel_m_s = number(f[7], 0) * (1852.0 / 3600.0);
    gps.cog_rad = std::remainder(number(f[8], 0, 360), 360.0) * kRad;
    gps.vel_n_m_s = gps.vel_m_s * std::cos(gps.cog_rad);
    gps.vel_e_m_s = gps.vel_m_s * std::sin(gps.cog_rad);
    // RMC has no down component. Never advertise a complete NED velocity.
    gps.vel_ned_valid = false;
  }

  int64_t utc, first_us;
  bool have_rmc{}, have_hpr{};
  Gps gps;
};

struct Accuracy
{
  int64_t gsa_us{}, gst_us{}, gst_utc{};
  float hdop{NAN}, vdop{NAN}, eph{NAN}, epv{NAN};

  void apply(Epoch & epoch, int64_t now) const
  {
    auto & gps = epoch.gps;
    if (now - gsa_us < 2 * kSecond) {
      if (!std::isfinite(gps.hdop)) {gps.hdop = hdop;}
      gps.vdop = vdop;
    }
    const auto age = (epoch.utc - gst_utc + kDay) % kDay;
    if (now - gst_us < 2 * kSecond && age < 2 * kSecond) {
      gps.eph = eph;
      gps.epv = epv;
    }
  }
};

class RtkDriver : public rclcpp::Node
{
public:
  RtkDriver()
  : Node("rtk_driver")
  {
    port_ = declare_parameter<std::string>("port", "/dev/ttyCH343USB0");
    const int baud = declare_parameter<int>("baud_rate", 115200);
    speed_ = baud_flag(baud);
    const auto topic = declare_parameter<std::string>("topic", "/fmu/out/vehicle_gps_position");
    offset_deg_ = declare_parameter<double>("heading_offset_deg", 0.0);
    if (port_.empty() || topic.empty() || !std::isfinite(offset_deg_)) {
      throw std::invalid_argument("Invalid port, topic or heading_offset_deg");
    }
    offset_deg_ = std::remainder(offset_deg_, 360.0);
    publisher_ = create_publisher<Gps>(topic, rclcpp::SensorDataQoS());
    timer_ = create_wall_timer(5ms, [this]() {receive();});
    RCLCPP_INFO(
      get_logger(), "%s %d 8N1 -> %s, heading offset %.2f deg",
      port_.c_str(), baud, topic.c_str(), offset_deg_);
  }

  ~RtkDriver() override
  {
    if (fd_ >= 0) {::close(fd_);}
  }

private:
  void disconnect(int error)
  {
    RCLCPP_WARN(
      get_logger(), "%s: %s, retrying in 1 s", port_.c_str(),
      error ? std::strerror(error) : "disconnected");
    if (fd_ >= 0) {::close(fd_);}
    fd_ = -1;
    retry_us_ = now_us() + kSecond;
    line_.clear();
    epochs_.clear();
    accuracy_ = {};
    last_utc_ = -1;
  }

  bool connect_serial()
  {
    if (now_us() < retry_us_) {return false;}
    fd_ = ::open(port_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    termios tty{};
    if (fd_ < 0 || ioctl(fd_, TIOCEXCL) < 0 || tcgetattr(fd_, &tty) < 0) {
      disconnect(errno);
      return false;
    }
    cfmakeraw(&tty);
    tty.c_cflag &= ~(PARENB | CSTOPB | CSIZE | CRTSCTS);
    tty.c_cflag |= CS8 | CLOCAL | CREAD;
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;
    if (cfsetispeed(&tty, speed_) || cfsetospeed(&tty, speed_) ||
      tcsetattr(fd_, TCSANOW, &tty))
    {
      disconnect(errno);
      return false;
    }
    last_publish_us_ = now_us();
    RCLCPP_INFO(get_logger(), "Serial connected: %s", port_.c_str());
    return true;
  }

  void receive()
  {
    if (fd_ < 0 && !connect_serial()) {return;}
    char buffer[4096];
    const auto count = ::read(fd_, buffer, sizeof(buffer));
    if (count == 0 || (count < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
      disconnect(count == 0 ? 0 : errno);
      return;
    }
    const int64_t now = now_us();
    for (ssize_t i = 0; i < count; ++i) {
      const char c = buffer[i];
      if (c == '$') {
        line_ = "$";
      } else if (c == '\r' || c == '\n') {
        if (!line_.empty()) {parse(line_, now);}
        line_.clear();
      } else if (line_.size() >= 256 || c < ' ' || c > '~') {
        line_.clear();
      } else if (!line_.empty()) {
        line_ += c;
      }
    }
    publish_ready(now);
    if (now - last_publish_us_ > 2 * kSecond) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "No usable GGA for 2 s. Check port, baud rate and UM982 output settings");
    }
  }

  void parse(View line, int64_t now)
  {
    Fields f{};
    if (!decode(line, f)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid NMEA frame or checksum");
      return;
    }
    const auto type = f[0].substr(2);
    if (type == "GSA") {
      const bool valid = f[2] == "2" || f[2] == "3";
      accuracy_.hdop = valid ? number(f[16], 0) : NAN;
      accuracy_.vdop = valid ? number(f[17], 0) : NAN;
      accuracy_.gsa_us = now;
      return;
    }
    const auto utc = utc_key(f[1]);
    if (utc < 0) {return;}
    if (type == "GST") {
      accuracy_.eph = std::hypot(number(f[6], 0), number(f[7], 0));
      accuracy_.epv = number(f[8], 0);
      accuracy_.gst_us = now;
      accuracy_.gst_utc = utc;
      return;
    }
    if (type != "GGA" && type != "RMC" && type != "HPR") {return;}
    // Ignore late repeats from recent epochs, including across UTC midnight.
    if (last_utc_ >= 0 && (last_utc_ - utc + kDay) % kDay < kSecond &&
      now - last_publish_us_ < kSecond)
    {return;}
    auto it = std::find_if(
      epochs_.begin(), epochs_.end(),
      [utc](const Epoch & epoch) {return epoch.utc == utc;});
    if (it == epochs_.end()) {
      epochs_.emplace_back(utc, now);
      it = std::prev(epochs_.end());
    }
    if (type == "GGA") {
      it->gga(f, now);
    } else if (type == "RMC") {
      it->rmc(f);
    } else {
      // UM982 GPHPR can be emitted as $GNHPR. QF is independent of GGA.
      const int quality = digits(f[5]);
      const auto heading = number(f[2], 0, 360);
      it->have_hpr = true;
      it->gps.heading = quality == 4 || quality == 5 ?
        std::remainder(heading - offset_deg_, 360.0) * kRad : NAN;
      RCLCPP_DEBUG(
        get_logger(), "HPR degrees: heading %.4f pitch %.4f roll %.4f QF %d",
        heading, number(f[3], -90, 90), number(f[4], -90, 90), quality);
    }
  }

  void publish_ready(int64_t now)
  {
    // Allow reordered sentences, but never reuse RMC/HPR across UTC epochs.
    while (!epochs_.empty()) {
      auto & epoch = epochs_.front();
      auto & gps = epoch.gps;
      const bool complete = gps.timestamp_sample && epoch.have_rmc && epoch.have_hpr;
      if (!complete && now - epoch.first_us < kPairTimeoutUs) {break;}
      if (gps.timestamp_sample) {
        accuracy_.apply(epoch, now);
        gps.timestamp = now;
        gps.timestamp_time_relative = gps.time_utc_usec ?
          static_cast<int32_t>(static_cast<int64_t>(gps.timestamp_sample) - now) : 0;
        gps.heading_offset = offset_deg_ * kRad;
        publisher_->publish(gps);
        last_utc_ = epoch.utc;
        last_publish_us_ = now;
        if (!epoch.have_rmc) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000, "No matching RMC, UTC date and speed unavailable");
        }
        if (!std::isfinite(gps.heading)) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 5000,
            "No matching valid UM982 HPR (QF 4/5); heading is NaN");
        }
      }
      epochs_.pop_front();
    }
  }

  int fd_{-1};
  speed_t speed_{};
  std::string port_, line_;
  double offset_deg_{};
  int64_t retry_us_{}, last_utc_{-1}, last_publish_us_{};
  Accuracy accuracy_;
  std::deque<Epoch> epochs_;
  rclcpp::Publisher<Gps>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<RtkDriver>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("rtk_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
