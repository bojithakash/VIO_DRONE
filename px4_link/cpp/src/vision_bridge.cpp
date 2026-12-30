// VIO -> PX4 vision bridge, C++. Same topics, parameters, gating and maths as px4_link/px4_vision_bridge.py (+ drone152_bringup/vision_bridge_node.py, where the reasons are written down).
//   /vio/odometry (map ENU-like, body = D435i IMU, FLU, looking d435i_pitch_down_deg down) -> /fmu/in/vehicle_visual_odometry (NED, body FRD, level)
//   N = y_map, E = x_map, D = -z_map.  Position stays the camera's: EKF2 removes the lever arm (EKF2_EV_POS_*).  Velocity NaN unless send_velocity.
// Time stamps are on the node clock (wall clock on the drone, sim time in SITL).
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>
using px4_msgs::msg::VehicleOdometry;
using V3 = std::array<double, 3>;
using M3 = std::array<V3, 3>;
using Q4 = std::array<double, 4>;      // w x y z

static M3 toR(double x, double y, double z, double w) {
  double n = std::sqrt(x*x + y*y + z*z + w*w); if (n == 0.0) n = 1.0;
  x /= n; y /= n; z /= n; w /= n;
  return {{{1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)}, {2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)}, {2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)}}};
}
static Q4 toQ(const M3 & R) {
  const double t = R[0][0] + R[1][1] + R[2][2]; Q4 q{};
  if (t > 0) {
    const double s = std::sqrt(t + 1.0) * 2; q = {0.25*s, (R[2][1] - R[1][2])/s, (R[0][2] - R[2][0])/s, (R[1][0] - R[0][1])/s};
  } else {
    int i = 0; if (R[1][1] > R[i][i]) i = 1; if (R[2][2] > R[i][i]) i = 2;
    const int j = (i + 1) % 3, k = (i + 2) % 3; const double s = std::sqrt(1.0 + R[i][i] - R[j][j] - R[k][k]) * 2;
    q[0] = (R[k][j] - R[j][k])/s; q[1 + i] = 0.25*s; q[1 + j] = (R[j][i] + R[i][j])/s; q[1 + k] = (R[k][i] + R[i][k])/s;
  }
  if (q[0] < 0) for (auto & v : q) v = -v;
  return q;
}
// value of "key": in vio_guard's flat status JSON; empty if absent
static std::string jsonValue(const std::string & s, const std::string & key) {
  size_t i = s.find("\"" + key + "\""); if (i == std::string::npos) return "";
  i = s.find(':', i + key.size() + 2); if (i == std::string::npos) return "";
  i = s.find_first_not_of(" \t", i + 1); if (i == std::string::npos) return "";
  if (s[i] == '"') { const size_t e = s.find('"', i + 1); return e == std::string::npos ? "" : s.substr(i + 1, e - i - 1); }
  return s.substr(i, s.find_first_of(",} \t", i) - i);
}

class VisionBridge : public rclcpp::Node {
public:
  VisionBridge() : Node("vision_bridge") {
    rate_ = declare_parameter("rate_hz", 50.0);
    const auto topic = declare_parameter<std::string>("px4_topic", "/fmu/in/vehicle_visual_odometry");
    min_var_ = declare_parameter("min_variance", 1e-4);
    send_degraded_ = declare_parameter("send_degraded", true);
    max_age_ = declare_parameter("max_age_s", 0.5);
    send_velocity_ = declare_parameter("send_velocity", false);
    const auto mount = declare_parameter<std::string>("mount_file", "");
    const double deg = YAML::LoadFile(mount)["d435i_pitch_down_deg"].as<double>();      // throws (node does not start) without a mount: never fly with a guessed tilt
    pitch_ = deg * M_PI / 180.0;
    RCLCPP_INFO(get_logger(), "C++ vision bridge; camera mount removed from the attitude sent to PX4: %.1f deg down", deg);
    pub_ = create_publisher<VehicleOdometry>(topic, rclcpp::QoS(1).best_effort().transient_local());
    pub_dbg_ = create_publisher<geometry_msgs::msg::PoseStamped>("/vision_bridge/pose_ned", 5);
    pub_st_ = create_publisher<std_msgs::msg::String>("/vision_bridge/status", 5);
    sub_ = create_subscription<nav_msgs::msg::Odometry>("/vio/odometry", 20, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdom(*m); });
    sub_st_ = create_subscription<std_msgs::msg::String>("/vio/status", 10, [this](std_msgs::msg::String::ConstSharedPtr m) { onStatus(m->data); });
    timer_ = rclcpp::create_timer(this, get_clock(), std::chrono::seconds(1), [this] { status(); });
  }

private:
  void onStatus(const std::string & s) {
    if (s.empty() || s.front() != '{' || s.back() != '}') return;
    const auto st = jsonValue(s, "state"), ep = jsonValue(s, "epoch");
    state_ = st.empty() ? "?" : st; valid_ = jsonValue(s, "valid") == "true"; epoch_ = ep.empty() ? 0 : std::atoi(ep.c_str());
  }

  void onOdom(const nav_msgs::msg::Odometry & m) {
    const double t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9;
    const bool ok = valid_ && (state_ == "OK" || (send_degraded_ && state_ == "DEGRADED"));
    if (!ok || t - last_t_ < 1.0 / rate_ - 1e-4) return;
    const int64_t now_ns = now().nanoseconds(); const double age = (now_ns - rclcpp::Time(m.header.stamp).nanoseconds()) * 1e-9;
    if (age > max_age_ || age < -0.05) { ++dropped_; return; }
    last_t_ = t; last_age_ = std::max(age, 0.0);

    const auto & p = m.pose.pose.position; const auto & o = m.pose.pose.orientation; const auto & v = m.twist.twist.linear; const auto & w = m.twist.twist.angular;
    const double h = pitch_ / 2, by = -std::sin(h), bw = std::cos(h);                                                    // q_imu * Ry(+pitch)^T: camera -> level PX4 body
    const M3 E = toR(o.x*bw - o.z*by, o.w*by + o.y*bw, o.z*bw + o.x*by, o.w*bw - o.y*by);
    const double c = std::cos(pitch_), s = std::sin(pitch_); const V3 wb{c*w.x + s*w.z, w.y, -s*w.x + c*w.z};              // Ry(+pitch) * w_imu
    const M3 R{{{E[1][0], -E[1][1], -E[1][2]}, {E[0][0], -E[0][1], -E[0][2]}, {-E[2][0], E[2][1], E[2][2]}}};             // T_ned_enu * R * diag(1,-1,-1)
    const float nan = std::numeric_limits<float>::quiet_NaN(); const auto & C = m.pose.covariance; const auto & D = m.twist.covariance;
    auto var = [this](double x) { return static_cast<float>(std::max(x, min_var_)); };
    ned_ = {p.y, p.x, -p.z}; yaw_ = std::atan2(R[1][0], R[0][0]); has_ = true;

    VehicleOdometry d;
    d.timestamp = static_cast<uint64_t>(now_ns / 1000); d.timestamp_sample = static_cast<uint64_t>((now_ns - static_cast<int64_t>(last_age_ * 1e9)) / 1000);
    d.pose_frame = VehicleOdometry::POSE_FRAME_NED; d.velocity_frame = VehicleOdometry::VELOCITY_FRAME_NED;
    const Q4 q = toQ(R); for (int i = 0; i < 4; ++i) d.q[i] = static_cast<float>(q[i]);
    const V3 vf{v.x, -v.y, -v.z}, wf{wb[0], -wb[1], -wb[2]};
    for (int i = 0; i < 3; ++i) {
      d.position[i] = static_cast<float>(ned_[i]); d.angular_velocity[i] = static_cast<float>(wf[i]);
      d.velocity[i] = send_velocity_ ? static_cast<float>(R[i][0]*vf[0] + R[i][1]*vf[1] + R[i][2]*vf[2]) : nan;
    }
    d.position_variance = {var(C[7]), var(C[0]), var(C[14])};
    d.orientation_variance = {var(C[21]), var(C[28]), var(C[35])};
    if (send_velocity_) d.velocity_variance = {var(D[7]), var(D[0]), var(D[14])}; else d.velocity_variance = {nan, nan, nan};
    d.reset_counter = static_cast<uint8_t>(epoch_ & 0xFF); d.quality = state_ == "OK" ? 100 : 40;
    pub_->publish(d); ++sent_;

    geometry_msgs::msg::PoseStamped g; g.header = m.header; g.header.frame_id = "ned";
    g.pose.position.x = ned_[0]; g.pose.position.y = ned_[1]; g.pose.position.z = ned_[2]; g.pose.orientation.w = 1.0; pub_dbg_->publish(g);
  }

  void status() {
    char ned[96] = "null", b[400];
    if (has_) std::snprintf(ned, sizeof ned, "[%.3f, %.3f, %.3f]", ned_[0], ned_[1], ned_[2]);
    std::snprintf(b, sizeof b, "{\"state\": \"%.40s\", \"valid\": %s, \"epoch\": %d, \"sent_total\": %llu, \"dropped_stale\": %llu, \"last_age_ms\": %.1f, \"ned_m\": %s, \"yaw_ned_deg\": %.1f}",
      state_.c_str(), valid_ ? "true" : "false", epoch_, static_cast<unsigned long long>(sent_), static_cast<unsigned long long>(dropped_), last_age_ * 1e3, ned, yaw_ * 180.0 / M_PI);
    std_msgs::msg::String s; s.data = b; pub_st_->publish(s);
  }

  double rate_, min_var_, max_age_, pitch_ = 0, last_t_ = -1.0, last_age_ = 0, yaw_ = 0; bool send_degraded_, send_velocity_, valid_ = false, has_ = false;
  std::string state_ = "INITIALIZING"; int epoch_ = 0; uint64_t sent_ = 0, dropped_ = 0; V3 ned_{};
  rclcpp::Publisher<VehicleOdometry>::SharedPtr pub_; rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_dbg_; rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_st_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_; rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_st_; rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<VisionBridge>()); rclcpp::shutdown(); return 0; }
