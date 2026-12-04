#include "robotic_arm_pjbl_hardware/esp32_system.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace robotic_arm_pjbl_hardware
{
using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace
{
constexpr double DEG = M_PI / 180.0;
constexpr double VEL_FILTER = 0.2;     // low-pass kecepatan hasil turunan ADC
constexpr double VEL_DEADBAND = 0.05;  // rad/s, di bawah ini dianggap diam (noise ADC)
constexpr int ACTIVATE_WAIT_S = 5;     // tunggu feedback pertama (board bisa reset saat port dibuka)

rclcpp::Logger logger() {return rclcpp::get_logger("Esp32System");}

speed_t to_speed(int baud)
{
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return 0;
  }
}
}  // namespace

CallbackReturn Esp32System::on_init(const hardware_interface::HardwareInfo & info)
{
  // Bentuk on_init(HardwareInfo) sengaja dipakai agar bisa di-build di semua rilis Jazzy;
  // rilis baru menandainya deprecated, jadi peringatannya dimatikan di sini saja.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }
#pragma GCC diagnostic pop
  auto param = [this](const std::string & key, const std::string & fallback) {
      auto it = info_.hardware_parameters.find(key);
      return it == info_.hardware_parameters.end() ? fallback : it->second;
    };
  try {
    port_ = param("serial_port", "/dev/ttyACM0");
    baud_ = std::stoi(param("baud_rate", "115200"));
    timeout_ = std::stod(param("feedback_timeout", "0.5"));
    const std::string fb = param("use_feedback", "true");
    use_feedback_ = !(fb == "false" || fb == "False" || fb == "0");
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "Parameter hardware tidak valid: %s", e.what());
    return CallbackReturn::ERROR;
  }
  if (to_speed(baud_) == 0) {
    RCLCPP_ERROR(logger(), "baud_rate %d tidak didukung", baud_);
    return CallbackReturn::ERROR;
  }
  for (const auto & joint : info_.joints) {
    if (joint.command_interfaces.size() != 1 ||
      joint.command_interfaces[0].name != hardware_interface::HW_IF_POSITION)
    {
      RCLCPP_ERROR(logger(), "Joint %s harus punya tepat 1 command interface 'position'",
        joint.name.c_str());
      return CallbackReturn::ERROR;
    }
  }
  const size_t n = info_.joints.size();
  pos_.assign(n, 0.0);
  vel_.assign(n, 0.0);
  cmd_.assign(n, std::nan(""));
  fb_deg_.assign(n, 0.0);
  // posisi awal tiap joint: <param name="initial_value"> pada state interface position
  init_.assign(n, std::nan(""));
  for (size_t i = 0; i < n; ++i) {
    for (const auto & si : info_.joints[i].state_interfaces) {
      if (si.name == hardware_interface::HW_IF_POSITION) {
        auto it = si.parameters.find("initial_value");
        if (it != si.parameters.end()) {
          try {init_[i] = std::stod(it->second);} catch (const std::exception &) {}
        }
      }
    }
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn Esp32System::on_configure(const rclcpp_lifecycle::State &)
{
  return open_port() ? CallbackReturn::SUCCESS : CallbackReturn::ERROR;
}

CallbackReturn Esp32System::on_cleanup(const rclcpp_lifecycle::State &)
{
  close_port();
  return CallbackReturn::SUCCESS;
}

CallbackReturn Esp32System::on_activate(const rclcpp_lifecycle::State &)
{
  // Tunggu feedback pertama, lalu jadikan posisi terukur sebagai perintah awal
  // supaya servo tidak melompat saat di-attach oleh ESP32.
  rx_buf_.clear();
  tcflush(fd_, TCIFLUSH);
  const auto deadline =
    std::chrono::steady_clock::now() + std::chrono::seconds(ACTIVATE_WAIT_S);
  int r = 0;
  while ((r = poll_feedback()) == 0 && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  if (r <= 0) {
    RCLCPP_ERROR(logger(), "Tidak ada data dari ESP32 di %s (cek firmware dan kabel USB)",
      port_.c_str());
    return CallbackReturn::ERROR;
  }
  // Perintah pertama = posisi awal dari URDF (initial_value); jika tidak ada,
  // posisi terukur ADC, supaya servo tidak melompat saat di-attach oleh ESP32.
  for (size_t i = 0; i < pos_.size(); ++i) {
    const double measured = fb_deg_[i] * DEG;
    cmd_[i] = std::isfinite(init_[i]) ? init_[i] : measured;
    pos_[i] = use_feedback_ ? measured : cmd_[i];
    vel_[i] = 0.0;
  }
  last_feedback_s_ = -1.0;
  RCLCPP_INFO(logger(), "ESP32 terhubung di %s (%s)", port_.c_str(),
    use_feedback_ ? "posisi dari feedback ADC" : "posisi dari perintah, feedback ADC diabaikan");
  return CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> Esp32System::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &pos_[i]);
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &vel_[i]);
  }
  return out;
}

std::vector<hardware_interface::CommandInterface> Esp32System::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> out;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    out.emplace_back(info_.joints[i].name, hardware_interface::HW_IF_POSITION, &cmd_[i]);
  }
  return out;
}

return_type Esp32System::read(const rclcpp::Time & time, const rclcpp::Duration &)
{
  const int r = poll_feedback();
  if (r < 0) {
    RCLCPP_ERROR(logger(), "Koneksi serial %s terputus", port_.c_str());
    return return_type::ERROR;
  }
  const double now = time.seconds();
  if (!use_feedback_) {
    // tanpa feedback: posisi = perintah terakhir (ADC tetap dibaca untuk cek koneksi)
    for (size_t i = 0; i < pos_.size(); ++i) {
      if (std::isfinite(cmd_[i])) {pos_[i] = cmd_[i];}
      vel_[i] = 0.0;
    }
  }
  if (r > 0) {
    const double dt = last_feedback_s_ < 0.0 ? 0.0 : now - last_feedback_s_;
    for (size_t i = 0; i < pos_.size() && use_feedback_; ++i) {
      const double q = fb_deg_[i] * DEG;
      const double v_raw = dt > 1e-4 ? (q - pos_[i]) / dt : 0.0;
      const double v = vel_[i] + VEL_FILTER * (v_raw - vel_[i]);
      vel_[i] = std::abs(v) < VEL_DEADBAND ? 0.0 : v;
      pos_[i] = q;
    }
    last_feedback_s_ = now;
  } else if (last_feedback_s_ >= 0.0 && now - last_feedback_s_ > timeout_) {
    RCLCPP_ERROR(logger(), "Feedback ESP32 berhenti lebih dari %.2f s", timeout_);
    return return_type::ERROR;
  }
  return return_type::OK;
}

return_type Esp32System::write(const rclcpp::Time &, const rclcpp::Duration &)
{
  std::string line = "C";
  char num[24];
  for (double c : cmd_) {
    if (!std::isfinite(c)) {
      return return_type::OK;  // belum ada perintah dari controller
    }
    std::snprintf(num, sizeof(num), ",%.2f", c / DEG);
    line += num;
  }
  line += '\n';
  const ssize_t n = ::write(fd_, line.data(), line.size());
  if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
    RCLCPP_ERROR(logger(), "Gagal menulis ke %s: %s", port_.c_str(), std::strerror(errno));
    return return_type::ERROR;
  }
  return return_type::OK;
}

bool Esp32System::open_port()
{
  fd_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    RCLCPP_ERROR(logger(), "Gagal membuka %s: %s", port_.c_str(), std::strerror(errno));
    return false;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    RCLCPP_ERROR(logger(), "tcgetattr gagal: %s", std::strerror(errno));
    close_port();
    return false;
  }
  cfmakeraw(&tty);
  cfsetispeed(&tty, to_speed(baud_));
  cfsetospeed(&tty, to_speed(baud_));
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CRTSCTS;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(logger(), "tcsetattr gagal: %s", std::strerror(errno));
    close_port();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  return true;
}

void Esp32System::close_port()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

int Esp32System::poll_feedback()
{
  char buf[512];
  while (true) {
    const ssize_t n = ::read(fd_, buf, sizeof(buf));
    if (n > 0) {
      rx_buf_.append(buf, static_cast<size_t>(n));
      continue;
    }
    if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      break;
    }
    return -1;  // EIO dsb: kabel dicabut
  }
  bool got = false;
  size_t end;
  while ((end = rx_buf_.find('\n')) != std::string::npos) {
    const std::string line = rx_buf_.substr(0, end);
    rx_buf_.erase(0, end + 1);
    got = parse_state(line) || got;
  }
  if (rx_buf_.size() > 4096) {
    rx_buf_.clear();
  }
  return got ? 1 : 0;
}

bool Esp32System::parse_state(const std::string & line)
{
  if (line.size() < 2 || line[0] != 'S' || line[1] != ',') {
    return false;
  }
  std::vector<double> v;
  v.reserve(fb_deg_.size());
  const char * p = line.c_str() + 2;
  for (size_t i = 0; i < fb_deg_.size(); ++i) {
    char * endp = nullptr;
    const double x = std::strtod(p, &endp);
    if (endp == p) {
      return false;  // baris rusak: abaikan
    }
    v.push_back(x);
    p = (*endp == ',') ? endp + 1 : endp;
  }
  fb_deg_ = v;
  return true;
}

}  // namespace robotic_arm_pjbl_hardware

PLUGINLIB_EXPORT_CLASS(robotic_arm_pjbl_hardware::Esp32System, hardware_interface::SystemInterface)
