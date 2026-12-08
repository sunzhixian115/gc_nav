// 把 FAST-LIO 的 IMU 位姿 (camera_init -> body) 转成车体中心位姿 (odom -> base_link)，并压到 2D。
//
// 坐标关系：
//   odom        = 开机时车体中心在地面的位姿
//   camera_init = 开机时 IMU 的位姿，因此 T_odom_camerainit = T_base_imu
//   T_odom_base(t) = T_base_imu * T_camerainit_body(t) * T_base_imu^-1
//
// 发布：
//   静态 TF  map -> odom          （开机位姿，默认右下角启停区）
//   静态 TF  odom -> camera_init  （= 安装外参，仅用于在 map 下显示 LIO 点云）
//   TF       odom -> base_link    （2D）
//   /odom    nav_msgs/Odometry    （pose 2D，twist 为车体系差分速度）

#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

namespace
{
double normalizeAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

geometry_msgs::msg::Transform toMsg(const tf2::Transform & t)
{
  geometry_msgs::msg::Transform m;
  m.translation.x = t.getOrigin().x();
  m.translation.y = t.getOrigin().y();
  m.translation.z = t.getOrigin().z();
  m.rotation.x = t.getRotation().x();
  m.rotation.y = t.getRotation().y();
  m.rotation.z = t.getRotation().z();
  m.rotation.w = t.getRotation().w();
  return m;
}
}  // namespace

class LioOdomBridge : public rclcpp::Node
{
public:
  LioOdomBridge()
  : Node("lio_odom_bridge")
  {
    lio_odom_topic_ = declare_parameter<std::string>("lio_odom_topic", "/Odometry");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/odom");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    lio_frame_ = declare_parameter<std::string>("lio_frame", "camera_init");
    const double sx = declare_parameter<double>("start_x", 0.0);
    const double sy = declare_parameter<double>("start_y", 0.0);
    const double syaw = declare_parameter<double>("start_yaw", 0.0);
    const auto xyz = declare_parameter<std::vector<double>>("base_to_imu_xyz", {0.0, 0.0, 0.0});
    const auto rpy = declare_parameter<std::vector<double>>("base_to_imu_rpy", {0.0, 0.0, 0.0});
    alpha_ = declare_parameter<double>("twist_lpf_alpha", 0.5);
    jump_warn_dist_ = declare_parameter<double>("jump_warn_dist", 0.3);

    if (xyz.size() != 3 || rpy.size() != 3) {
      throw std::invalid_argument("base_to_imu_xyz / base_to_imu_rpy 必须是 3 个元素");
    }
    tf2::Quaternion q;
    q.setRPY(rpy[0], rpy[1], rpy[2]);
    T_base_imu_ = tf2::Transform(q, tf2::Vector3(xyz[0], xyz[1], xyz[2]));
    T_imu_base_ = T_base_imu_.inverse();

    tf2::Quaternion qs;
    qs.setRPY(0.0, 0.0, syaw);
    const tf2::Transform T_map_odom(qs, tf2::Vector3(sx, sy, 0.0));

    static_tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    tf_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    const auto now = this->now();
    geometry_msgs::msg::TransformStamped s1, s2;
    s1.header.stamp = now;
    s1.header.frame_id = map_frame_;
    s1.child_frame_id = odom_frame_;
    s1.transform = toMsg(T_map_odom);
    s2.header.stamp = now;
    s2.header.frame_id = odom_frame_;
    s2.child_frame_id = lio_frame_;
    s2.transform = toMsg(T_base_imu_);
    static_tf_->sendTransform({s1, s2});

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_topic_, 10);
    lio_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      lio_odom_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LioOdomBridge::onLioOdom, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "start pose (%.3f, %.3f, %.1f deg), imu xyz=(%.3f %.3f %.3f) rpy=(%.3f %.3f %.3f)",
      sx, sy, syaw * 180.0 / M_PI, xyz[0], xyz[1], xyz[2], rpy[0], rpy[1], rpy[2]);
  }

private:
  void onLioOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const auto & p = msg->pose.pose;
    const tf2::Transform T_ci_body(
      tf2::Quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w),
      tf2::Vector3(p.position.x, p.position.y, p.position.z));

    const tf2::Transform T_odom_base = T_base_imu_ * T_ci_body * T_imu_base_;

    double roll, pitch, yaw;
    tf2::Matrix3x3(T_odom_base.getRotation()).getRPY(roll, pitch, yaw);
    const double x = T_odom_base.getOrigin().x();
    const double y = T_odom_base.getOrigin().y();
    const rclcpp::Time stamp(msg->header.stamp, RCL_ROS_TIME);

    if (has_last_) {
      const double dt = (stamp - last_stamp_).seconds();
      if (dt <= 0.0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "LIO 时间戳未递增 (dt=%.4f)，丢弃", dt);
        return;
      }
      const double dx = x - last_x_;
      const double dy = y - last_y_;
      if (std::hypot(dx, dy) > jump_warn_dist_) {
        RCLCPP_WARN(get_logger(), "位姿跳变 %.3f m (dt=%.3f s)", std::hypot(dx, dy), dt);
      }
      if (dt < 0.5) {
        // odom 系位移旋到车体系
        const double c = std::cos(yaw), s = std::sin(yaw);
        const double vx = (c * dx + s * dy) / dt;
        const double vy = (-s * dx + c * dy) / dt;
        const double wz = normalizeAngle(yaw - last_yaw_) / dt;
        vx_ += alpha_ * (vx - vx_);
        vy_ += alpha_ * (vy - vy_);
        wz_ += alpha_ * (wz - wz_);
      } else {
        vx_ = vy_ = wz_ = 0.0;
      }
    }
    has_last_ = true;
    last_stamp_ = stamp;
    last_x_ = x;
    last_y_ = y;
    last_yaw_ = yaw;

    tf2::Quaternion q2d;
    q2d.setRPY(0.0, 0.0, yaw);

    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = msg->header.stamp;
    tf.header.frame_id = odom_frame_;
    tf.child_frame_id = base_frame_;
    tf.transform.translation.x = x;
    tf.transform.translation.y = y;
    tf.transform.rotation.x = q2d.x();
    tf.transform.rotation.y = q2d.y();
    tf.transform.rotation.z = q2d.z();
    tf.transform.rotation.w = q2d.w();
    tf_->sendTransform(tf);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg->header.stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x;
    odom.pose.pose.position.y = y;
    odom.pose.pose.orientation = tf.transform.rotation;
    odom.twist.twist.linear.x = vx_;
    odom.twist.twist.linear.y = vy_;
    odom.twist.twist.angular.z = wz_;
    odom_pub_->publish(odom);
  }

  std::string lio_odom_topic_, odom_topic_, map_frame_, odom_frame_, base_frame_, lio_frame_;
  tf2::Transform T_base_imu_, T_imu_base_;
  double alpha_{0.5}, jump_warn_dist_{0.3};

  bool has_last_{false};
  rclcpp::Time last_stamp_;
  double last_x_{0.0}, last_y_{0.0}, last_yaw_{0.0};
  double vx_{0.0}, vy_{0.0}, wz_{0.0};

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lio_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LioOdomBridge>());
  rclcpp::shutdown();
  return 0;
}
