// 导航 <-> 电控 串口节点
//
// 订阅  /cmd_vel   (geometry_msgs/Twist)      MPPI 输出的速度
//       /nav_cmd   (carry_interfaces/NavCmd)   点位执行节点给的 point_idx / arrive
// 发布  /mcu_status (carry_interfaces/McuStatus) 电控状态
// 串口  50Hz 发 NavToMcu；持续读 McuToNav
//
// 安全规则：
//   - arrive=1 时速度强制为 0（作业期间底盘归电控）
//   - /cmd_vel 超过 cmd_timeout 未更新，速度发 0
//   - 串口断开时每秒重连

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <carry_interfaces/msg/mcu_status.hpp>
#include <carry_interfaces/msg/nav_cmd.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <serial/serial.h>

#include "carry_serial/crc16.h"
#include "carry_serial/protocol.hpp"

using namespace std::chrono_literals;
using carry_interfaces::msg::McuStatus;
using carry_interfaces::msg::NavCmd;
using carry_serial::McuToNav;
using carry_serial::NavToMcu;

class ChassisSerial : public rclcpp::Node
{
public:
  static constexpr const char * kSerialPort = "/dev/ttyUSB0";
  ChassisSerial()
  : Node("chassis_serial")
  {
    port_name_ = kSerialPort;
    baud_ = declare_parameter<int>("baud", 115200);
    send_rate_ = declare_parameter<double>("send_rate", 50.0);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.2);
    mcu_timeout_ = declare_parameter<double>("mcu_timeout", 0.3);
    max_lin_ = declare_parameter<double>("max_linear", 1.0);
    max_ang_ = declare_parameter<double>("max_angular", 3.0);

    status_pub_ = create_publisher<McuStatus>("/mcu_status", 10);
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10, [this](geometry_msgs::msg::Twist::SharedPtr m) {
        last_twist_ = *m;
        last_twist_time_ = now();
        has_twist_ = true;
      });
    nav_cmd_sub_ = create_subscription<NavCmd>(
      "/nav_cmd", 10, [this](NavCmd::SharedPtr m) {nav_cmd_ = *m;});

    tryOpen();
    send_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / send_rate_), [this] {sendFrame();});
    recv_timer_ = create_wall_timer(5ms, [this] {readSerial();});
    reopen_timer_ = create_wall_timer(1s, [this] {
        if (!port_.isOpen()) {tryOpen();}
      });
    status_timer_ = create_wall_timer(100ms, [this] {publishStatus();});
  }

private:
  void tryOpen()
  {
    try {
      port_.setPort(port_name_);
      port_.setBaudrate(static_cast<uint32_t>(baud_));
      auto to = serial::Timeout::simpleTimeout(10);
      port_.setTimeout(to);
      port_.open();
      RCLCPP_INFO(get_logger(), "串口已打开: %s @ %d", port_name_.c_str(), baud_);
      buffer_.clear();
    } catch (const std::exception & e) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "串口打开失败 %s: %s", port_name_.c_str(), e.what());
    }
  }

  void closeOnError(const char * what)
  {
    RCLCPP_ERROR(get_logger(), "串口异常(%s)，关闭后重连", what);
    try {
      port_.close();
    } catch (...) {
    }
  }

  static float clampf(double v, double lim)
  {
    if (!std::isfinite(v)) {return 0.0f;}
    return static_cast<float>(std::clamp(v, -lim, lim));
  }

  void sendFrame()
  {
    if (!port_.isOpen()) {return;}

    NavToMcu f{};
    f.header = carry_serial::kNavHeader;
    f.point_idx = nav_cmd_.point_idx;
    f.arrive = nav_cmd_.arrive;

    const bool fresh = has_twist_ && (now() - last_twist_time_).seconds() < cmd_timeout_;
    if (fresh && f.arrive == 0) {
      f.vx = clampf(last_twist_.linear.x, max_lin_);
      f.vy = clampf(last_twist_.linear.y, max_lin_);
      f.wz = clampf(last_twist_.angular.z, max_ang_);
    }
    append_CRC16_check_sum(reinterpret_cast<uint8_t *>(&f), sizeof(f));

    try {
      port_.write(reinterpret_cast<const uint8_t *>(&f), sizeof(f));
    } catch (const std::exception & e) {
      closeOnError(e.what());
    }
  }

  void readSerial()
  {
    if (!port_.isOpen()) {return;}
    try {
      const size_t n = port_.available();
      if (n == 0) {return;}
      std::vector<uint8_t> tmp(n);
      const size_t got = port_.read(tmp.data(), n);
      buffer_.insert(buffer_.end(), tmp.begin(), tmp.begin() + got);
    } catch (const std::exception & e) {
      closeOnError(e.what());
      return;
    }
    processBuffer();
  }

  void processBuffer()
  {
    constexpr size_t L = sizeof(McuToNav);
    while (buffer_.size() >= L) {
      auto it = std::find(buffer_.begin(), buffer_.end(), carry_serial::kMcuHeader);
      if (it == buffer_.end()) {
        buffer_.clear();
        return;
      }
      buffer_.erase(buffer_.begin(), it);
      if (buffer_.size() < L) {return;}

      if (!verify_CRC16_check_sum(buffer_.data(), L)) {
        ++crc_errors_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "CRC 错误，累计 %lu", crc_errors_);
        buffer_.erase(buffer_.begin());
        continue;
      }

      McuToNav f;
      std::memcpy(&f, buffer_.data(), L);
      buffer_.erase(buffer_.begin(), buffer_.begin() + L);

      if (f.state > carry_serial::kFailed) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "未知 state=%u，忽略", f.state);
        continue;
      }
      const bool changed = !has_mcu_ || f.state != mcu_.state || f.point_idx != mcu_.point_idx;
      mcu_ = f;
      has_mcu_ = true;
      last_mcu_time_ = now();
      if (changed) {
        RCLCPP_INFO(get_logger(), "电控: state=%u point_idx=%u", f.state, f.point_idx);
        publishStatus();
      }
    }
  }

  void publishStatus()
  {
    McuStatus s;
    s.link_ok = has_mcu_ && (now() - last_mcu_time_).seconds() < mcu_timeout_;
    s.state = has_mcu_ ? mcu_.state : 0;
    s.point_idx = has_mcu_ ? mcu_.point_idx : 0;
    if (has_mcu_ && !s.link_ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "电控 %.1fs 无数据", mcu_timeout_);
    }
    status_pub_->publish(s);
  }

  std::string port_name_;
  int baud_{115200};
  double send_rate_{50.0}, cmd_timeout_{0.2}, mcu_timeout_{0.3}, max_lin_{1.0}, max_ang_{3.0};

  serial::Serial port_;
  std::vector<uint8_t> buffer_;
  unsigned long crc_errors_{0};

  geometry_msgs::msg::Twist last_twist_;
  rclcpp::Time last_twist_time_{0, 0, RCL_ROS_TIME};
  bool has_twist_{false};
  NavCmd nav_cmd_;

  McuToNav mcu_{};
  bool has_mcu_{false};
  rclcpp::Time last_mcu_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<McuStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<NavCmd>::SharedPtr nav_cmd_sub_;
  rclcpp::TimerBase::SharedPtr send_timer_, recv_timer_, reopen_timer_, status_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ChassisSerial>());
  rclcpp::shutdown();
  return 0;
}
