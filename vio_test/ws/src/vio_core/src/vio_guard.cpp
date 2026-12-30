// VIO output guard (C++ port of vio_core/vio_guard.py, same parameters/topics; ~10x cheaper at 400 Hz).
// OpenVINS /ov_msckf/odomimu (global frame, IMU optical axes, global velocity) ->
//   /vio/odometry, /vio/pose, /vio/path, TF odom->base_link (FLU, REP-103), static map->odom, base_link->camera_link,
//   /vio/status (JSON), /vio/valid.
// Validates every sample; holds last TF while LOST; restarts OpenVINS after prolonged loss and splices the new run
// onto the last valid pose (yaw + translation; both runs are gravity aligned). Output = LOCAL odometry (drifts).
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <Eigen/Geometry>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <sstream>

using nav_msgs::msg::Odometry;
using Clock = std::chrono::steady_clock;

static double mono() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }

class VioGuard : public rclcpp::Node {
public:
  VioGuard() : Node("vio_guard") {
    in_topic_ = declare_parameter("input_odom_topic", "/ov_msckf/odomimu");
    odom_f_ = declare_parameter("odom_frame", "odom");
    map_f_ = declare_parameter("map_frame", "map");
    base_f_ = declare_parameter("base_frame", "base_link");
    cam_f_ = declare_parameter("camera_frame", "camera_link");
    b2c_ = declare_parameter("base_to_camera_xyz", std::vector<double>{0.01174, 0.00552, -0.0051});
    v_max_ = declare_parameter("max_speed", 15.0);
    w_max_ = declare_parameter("max_angular_speed", 20.0);
    jump_ = declare_parameter("max_jump_speed", 40.0);
    max_std_ = declare_parameter("max_position_std", 0.5);
    min_feat_ = declare_parameter("min_features", 8);
    stale_s_ = declare_parameter("stale_timeout", 0.25);
    auto_restart_ = declare_parameter("auto_restart", true);
    restart_after_ = declare_parameter("restart_after", 3.0);
    restart_pat_ = declare_parameter("restart_process_pattern", "run_subscribe_msckf");
    deg_scale_ = declare_parameter("degraded_cov_scale", 10.0);
    path_hz_ = declare_parameter("path_rate", 5.0);
    path_max_ = declare_parameter("path_max_poses", 3000);
    pub_tf_ = declare_parameter("publish_tf", true);
    starve_feat_ = declare_parameter("starved_features", 3);
    starve_s_ = declare_parameter("starved_lost_after", 1.0);  // moving with < starved_features for this long => LOST

    M_ << 0, -1, 0, 0, 0, -1, 1, 0, 0;  // columns: FLU axes expressed in optical axes
    R_off_.setIdentity(); t_off_.setZero();

    auto be = rclcpp::QoS(100).best_effort();
    sub_ = create_subscription<Odometry>(in_topic_, be, std::bind(&VioGuard::onOdom, this, std::placeholders::_1));
    sub_m_ = create_subscription<sensor_msgs::msg::PointCloud2>("/ov_msckf/points_msckf", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { feat_[0] = m->width * m->height; feat_t_[0] = mono(); });
    sub_s_ = create_subscription<sensor_msgs::msg::PointCloud2>("/ov_msckf/points_slam", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { feat_[1] = m->width * m->height; feat_t_[1] = mono(); });
    pub_odom_ = create_publisher<Odometry>("vio/odometry", 10);
    pub_pose_ = create_publisher<geometry_msgs::msg::PoseStamped>("vio/pose", 10);
    pub_path_ = create_publisher<nav_msgs::msg::Path>("vio/path", 1);
    pub_status_ = create_publisher<std_msgs::msg::String>("vio/status", 10);
    pub_valid_ = create_publisher<std_msgs::msg::Bool>("vio/valid", 10);
    tfb_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    stfb_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
    publishStatic();
    path_.header.frame_id = odom_f_;
    rate_t0_ = mono();
    timer_status_ = create_wall_timer(std::chrono::milliseconds(100), std::bind(&VioGuard::onStatus, this));
    timer_hold_ = create_wall_timer(std::chrono::milliseconds(20), std::bind(&VioGuard::onHold, this));
  }

private:
  void publishStatic() {
    geometry_msgs::msg::TransformStamped a, b;
    a.header.stamp = b.header.stamp = now();
    a.header.frame_id = map_f_; a.child_frame_id = odom_f_; a.transform.rotation.w = 1.0;
    b.header.frame_id = base_f_; b.child_frame_id = cam_f_; b.transform.rotation.w = 1.0;
    b.transform.translation.x = b2c_[0]; b.transform.translation.y = b2c_[1]; b.transform.translation.z = b2c_[2];
    stfb_->sendTransform(std::vector<geometry_msgs::msg::TransformStamped>{a, b});
  }

  int nFeatures() const {
    double t = mono(); int n = 0;
    for (int i = 0; i < 2; i++) if (t - feat_t_[i] < 0.5) n += feat_[i];
    return n;
  }

  void setState(const std::string &s, const std::string &why) {
    if (s != state_) RCLCPP_WARN(get_logger(), "VIO state %s -> %s: %s", state_.c_str(), s.c_str(), why.c_str());
    state_ = s; reason_ = why;
  }
  void lost(const std::string &why) { setState("LOST", why); if (lost_since_ < 0) lost_since_ = mono(); }

  static double yawOf(const Eigen::Matrix3d &R) { return std::atan2(R(1, 0), R(0, 0)); }

  void onOdom(Odometry::ConstSharedPtr m) {
    last_rx_ = mono();
    const auto &p = m->pose.pose.position; const auto &q = m->pose.pose.orientation;
    const auto &v = m->twist.twist.linear; const auto &w = m->twist.twist.angular;
    double vals[13] = {p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z};
    for (double x : vals) if (!std::isfinite(x)) { lost("non-finite estimate"); return; }
    double stamp = m->header.stamp.sec + m->header.stamp.nanosec * 1e-9;
    Eigen::Vector3d pg(p.x, p.y, p.z), vg(v.x, v.y, v.z), wi(w.x, w.y, w.z);
    double speed = vg.norm(), wmag = wi.norm();
    if (have_prev_) {
      double dt = stamp - prev_t_;
      double jump = (dt > 0 && dt < 0.5) ? (pg - prev_p_).norm() / dt : 0.0;
      if (jump > jump_) { prev_t_ = stamp; prev_p_ = pg; lost("position jump " + std::to_string((int)jump) + " m/s equivalent"); return; }
    }
    have_prev_ = true; prev_t_ = stamp; prev_p_ = pg;
    if (speed > v_max_) { lost("speed " + std::to_string(speed) + " m/s above limit"); return; }
    if (wmag > w_max_) { lost("angular rate " + std::to_string(wmag) + " rad/s above limit"); return; }
    const auto &c = m->pose.covariance;
    double pos_std = std::sqrt(std::max(c[0] + c[7] + c[14], 0.0));
    if (pos_std > 4 * max_std_) { lost("position std " + std::to_string(pos_std) + " m"); return; }
    int nf = nFeatures();
    // Visual starvation: the filter is moving but (almost) no features constrain it -> IMU-only dead reckoning,
    // which diverges within seconds. Covariance alone does not catch it (filter stays overconfident).
    double tnow = mono();
    if (nf < starve_feat_ && speed > 0.1) {
      if (starved_since_ < 0) starved_since_ = tnow;
      if (tnow - starved_since_ > starve_s_) { lost("visual starvation: " + std::to_string(nf) + " features while moving for " + std::to_string(tnow - starved_since_).substr(0, 4) + " s"); return; }
    } else {
      starved_since_ = -1;
    }
    std::string degraded;
    if (pos_std > max_std_) degraded = "position std " + std::to_string(pos_std) + " m";
    else if (nf < min_feat_ && !(nf == 0 && speed < 0.05))  // nf==0 at ~0 speed = ZUPT updates (no feature clouds)
      degraded = "only " + std::to_string(nf) + " tracked features";
    lost_since_ = -1;

    Eigen::Matrix3d Rg = Eigen::Quaterniond(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
    if (need_splice_ && have_last_) {
      Eigen::Matrix3d Rn = Rg * M_;
      R_off_ = Eigen::AngleAxisd(yawOf(last_R_) - yawOf(Rn), Eigen::Vector3d::UnitZ()).toRotationMatrix();
      t_off_ = last_p_ - R_off_ * pg;
      need_splice_ = false; epoch_++;
      RCLCPP_WARN(get_logger(), "OpenVINS re-initialised: spliced onto last pose, epoch=%d", epoch_);
    }
    Eigen::Vector3d p_out = R_off_ * pg + t_off_;
    Eigen::Matrix3d R_out = R_off_ * Rg * M_;
    Eigen::Vector3d v_body = R_out.transpose() * (R_off_ * vg);
    Eigen::Vector3d w_body = M_.transpose() * wi;
    Eigen::Quaterniond qo(R_out); qo.normalize();
    last_p_ = p_out; last_R_ = R_out; have_last_ = true;
    setState(degraded.empty() ? "OK" : "DEGRADED", degraded.empty() ? "tracking nominal" : degraded);

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = m->header.stamp; t.header.frame_id = odom_f_; t.child_frame_id = base_f_;
    t.transform.translation.x = p_out.x(); t.transform.translation.y = p_out.y(); t.transform.translation.z = p_out.z();
    t.transform.rotation.x = qo.x(); t.transform.rotation.y = qo.y(); t.transform.rotation.z = qo.z(); t.transform.rotation.w = qo.w();
    last_tf_ = t; have_tf_ = true;
    if (pub_tf_) tfb_->sendTransform(t);

    Odometry o;
    o.header.stamp = m->header.stamp; o.header.frame_id = odom_f_; o.child_frame_id = base_f_;
    o.pose.pose.position.x = p_out.x(); o.pose.pose.position.y = p_out.y(); o.pose.pose.position.z = p_out.z();
    o.pose.pose.orientation = t.transform.rotation;
    o.twist.twist.linear.x = v_body.x(); o.twist.twist.linear.y = v_body.y(); o.twist.twist.linear.z = v_body.z();
    o.twist.twist.angular.x = w_body.x(); o.twist.twist.angular.y = w_body.y(); o.twist.twist.angular.z = w_body.z();
    double s = degraded.empty() ? 1.0 : deg_scale_;
    Eigen::Matrix<double, 6, 6> pc = Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>(c.data());
    pc.block<3, 3>(0, 0) = R_off_ * pc.block<3, 3>(0, 0) * R_off_.transpose();
    pc.block<3, 3>(3, 3) = R_off_ * pc.block<3, 3>(3, 3) * R_off_.transpose();
    for (int r = 0; r < 6; r++) for (int k = 0; k < 6; k++) {
      o.pose.covariance[6 * r + k] = pc(r, k) * s;
      o.twist.covariance[6 * r + k] = m->twist.covariance[6 * r + k] * s;
    }
    pub_odom_->publish(o);
    geometry_msgs::msg::PoseStamped ps; ps.header = o.header; ps.pose = o.pose.pose;
    pub_pose_->publish(ps);
    rate_n_++;
    double age = now().seconds() - stamp;
    age_ema_ = 0.98 * age_ema_ + 0.02 * age;
    if (stamp - last_path_t_ > 1.0 / path_hz_) {
      last_path_t_ = stamp;
      path_.header.stamp = m->header.stamp;
      path_.poses.push_back(ps);
      if ((int)path_.poses.size() > path_max_) path_.poses.erase(path_.poses.begin(), path_.poses.begin() + path_.poses.size() / 2);
      pub_path_->publish(path_);
    }
  }

  void onHold() {  // keep last valid TF alive while LOST / stale so TF consumers never see a gap
    if (!have_tf_ || !pub_tf_) return;
    bool stale = last_rx_ < 0 || mono() - last_rx_ > 0.05;
    if (stale || state_ == "LOST") { last_tf_.header.stamp = now(); tfb_->sendTransform(last_tf_); }
  }

  void onStatus() {
    double t = mono();
    if (last_rx_ > 0 && t - last_rx_ > stale_s_ && (state_ == "OK" || state_ == "DEGRADED")) lost("no estimate for " + std::to_string(t - last_rx_) + " s");
    if (state_ == "LOST" && lost_since_ < 0) lost_since_ = t;
    if (state_ == "LOST" && auto_restart_ && lost_since_ > 0 && t - lost_since_ > restart_after_) {
      RCLCPP_ERROR(get_logger(), "LOST for %.0f s -> restarting OpenVINS process", restart_after_);
      std::string cmd = "pkill -f " + restart_pat_;
      if (std::system(cmd.c_str()) != 0) RCLCPP_WARN(get_logger(), "pkill returned non-zero");
      restarts_++; need_splice_ = have_last_; lost_since_ = t + 5.0; have_prev_ = false; last_rx_ = -1; starved_since_ = -1;
    }
    if (t - rate_t0_ >= 1.0) { rate_ = rate_n_ / (t - rate_t0_); rate_n_ = 0; rate_t0_ = t; }
    bool valid = state_ == "OK" || state_ == "DEGRADED";
    std_msgs::msg::Bool b; b.data = valid; pub_valid_->publish(b);
    std::ostringstream js;
    js.setf(std::ios::fixed); js.precision(1);
    js << "{\"state\": \"" << state_ << "\", \"reason\": \"" << reason_ << "\", \"valid\": " << (valid ? "true" : "false")
       << ", \"epoch\": " << epoch_ << ", \"features\": " << nFeatures() << ", \"odom_rate_hz\": " << rate_
       << ", \"publish_age_ms\": " << age_ema_ * 1e3 << ", \"restarts\": " << restarts_
       << ", \"frame\": \"" << odom_f_ << "->" << base_f_ << " (local odometry, no global reference)\"}";
    std_msgs::msg::String sm; sm.data = js.str(); pub_status_->publish(sm);
  }

  std::string in_topic_, odom_f_, map_f_, base_f_, cam_f_, restart_pat_;
  std::vector<double> b2c_;
  double v_max_, w_max_, jump_, max_std_, stale_s_, restart_after_, deg_scale_, path_hz_;
  int min_feat_, path_max_, starve_feat_; bool auto_restart_, pub_tf_;
  double starve_s_, starved_since_ = -1;
  Eigen::Matrix3d M_, R_off_, last_R_; Eigen::Vector3d t_off_, last_p_, prev_p_;
  bool need_splice_ = false, have_last_ = false, have_prev_ = false, have_tf_ = false;
  double prev_t_ = 0, last_rx_ = -1, lost_since_ = -1, age_ema_ = 0, rate_t0_ = 0, rate_ = 0, last_path_t_ = 0;
  int rate_n_ = 0, epoch_ = 0, restarts_ = 0, feat_[2] = {0, 0};
  double feat_t_[2] = {0, 0};
  std::string state_ = "INITIALIZING", reason_ = "waiting for OpenVINS initialisation (keep still)";
  geometry_msgs::msg::TransformStamped last_tf_;
  nav_msgs::msg::Path path_;
  rclcpp::Subscription<Odometry>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_m_, sub_s_;
  rclcpp::Publisher<Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_pose_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_status_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_valid_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tfb_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> stfb_;
  rclcpp::TimerBase::SharedPtr timer_status_, timer_hold_;
};

int main(int argc, char **argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<VioGuard>()); rclcpp::shutdown(); return 0; }
