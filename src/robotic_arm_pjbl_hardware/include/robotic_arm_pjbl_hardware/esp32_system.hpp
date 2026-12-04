// Plugin ros2_control untuk ESP32-S3 lewat USB serial.
//
// Protokol (teks, satu pesan per baris '\n', urutan joint sama dengan <ros2_control>):
//   PC -> ESP32 : C,<j0>,<j1>,...   sudut target joint (derajat), dikirim tiap siklus write()
//   ESP32 -> PC : S,<j0>,<j1>,...   sudut terukur dari ADC (derajat), dikirim ESP32 ~100 Hz
//
// Parameter <hardware> di URDF:
//   serial_port       default /dev/ttyACM0
//   baud_rate         default 115200 (115200/230400/460800/921600)
//   feedback_timeout  default 0.5 s, batas waktu tanpa baris S sebelum dianggap putus

#pragma once

#include <string>
#include <vector>

#include "hardware_interface/system_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace robotic_arm_pjbl_hardware
{

class Esp32System : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  bool open_port();
  void close_port();
  int poll_feedback();  // -1 error, 0 tidak ada data baru, 1 ada data baru
  bool parse_state(const std::string & line);

  std::string port_;
  int baud_ = 115200;
  double timeout_ = 0.5;
  bool use_feedback_ = true;              // false: posisi = perintah (ADC diabaikan)
  std::vector<double> init_;              // posisi awal (rad) dari initial_value URDF
  int fd_ = -1;
  std::string rx_buf_;
  double last_feedback_s_ = -1.0;

  std::vector<double> pos_, vel_, cmd_;  // rad, rad/s, rad
  std::vector<double> fb_deg_;           // feedback terakhir dari ESP32 (derajat)
};

}  // namespace robotic_arm_pjbl_hardware
