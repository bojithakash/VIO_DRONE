// Lightweight mapper: D435i depth (16UC1, same sensor/stamp as infra1) + TF(odom->depth optical) ->
//   /vio/map_cloud : 3D point cloud (one averaged point per voxel, intensity = IR brightness)
//   /vio/map_2d    : 2D occupancy grid (height slice around base_link, ray-cast free space)
// Quality filters: flying-pixel rejection at depth edges, range limit, integrate only while VIO state == OK
// and angular rate is low (fast rotation smears depth), min hits per voxel. CPU bounded by pixel stride + rate.
// The map is accumulated on the (drifting) VIO pose: no loop closure / map correction.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <Eigen/Geometry>
#include <unordered_map>
#include <deque>
#include <cstring>
#include <cmath>

using std::placeholders::_1;

class Mapper : public rclcpp::Node {
public:
  Mapper() : Node("vio_mapper"), tfb_(get_clock()), tfl_(tfb_) {
    depth_topic_ = declare_parameter("depth_topic", "/camera/camera/depth/image_rect_raw");
    info_topic_ = declare_parameter("info_topic", "/camera/camera/depth/camera_info");
    ir_topic_ = declare_parameter("ir_topic", "/camera/camera/infra1/image_rect_raw");
    fixed_ = declare_parameter("fixed_frame", "odom");
    base_ = declare_parameter("base_frame", "base_link");
    stride_ = declare_parameter("pixel_stride", 4);
    max_rate_ = declare_parameter("max_input_rate", 10.0);
    zmin_ = declare_parameter("range_min", 0.3);
    zmax_ = declare_parameter("range_max", 3.5);
    edge_rel_ = declare_parameter("edge_rel_threshold", 0.04);   // neighbour depth jump (fraction of z) => flying pixel
    max_w_ = declare_parameter("max_angular_rate", 1.5);        // rad/s; above this frames are skipped
    require_ok_ = declare_parameter("require_vio_ok", true);
    vox_ = declare_parameter("voxel_size", 0.05);
    min_hits_ = declare_parameter("min_hits", 3);
    cloud_rate_ = declare_parameter("cloud_rate", 2.0);
    grid_rate_ = declare_parameter("grid_rate", 1.0);
    res_ = declare_parameter("grid_resolution", 0.05);
    gsize_ = declare_parameter("grid_size_m", 30.0);
    hmin_ = declare_parameter("slice_min_height", -0.3);   // relative to base_link
    hmax_ = declare_parameter("slice_max_height", 0.5);
    max_vox_ = declare_parameter("max_voxels", 500000);
    n_ = (int)(gsize_ / res_);
    logodds_.assign((size_t)n_ * n_, 0);
    sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(info_topic_, rclcpp::SensorDataQoS(), std::bind(&Mapper::onInfo, this, _1));
    sub_ = create_subscription<sensor_msgs::msg::Image>(depth_topic_, rclcpp::SensorDataQoS(), std::bind(&Mapper::onDepth, this, _1));
    sub_ir_ = create_subscription<sensor_msgs::msg::Image>(ir_topic_, rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Image::ConstSharedPtr m) {
      ir_.push_back(m); if (ir_.size() > 6) ir_.pop_front(); });
    sub_odom_ = create_subscription<nav_msgs::msg::Odometry>("/vio/odometry", 10, [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
      const auto &w = m->twist.twist.angular; wmag_ = std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z); });
    sub_status_ = create_subscription<std_msgs::msg::String>("/vio/status", 10, [this](std_msgs::msg::String::ConstSharedPtr m) {
      vio_ok_ = m->data.find("\"state\": \"OK\"") != std::string::npos; });
    pub_cloud_ = create_publisher<sensor_msgs::msg::PointCloud2>("vio/map_cloud", rclcpp::QoS(1).reliable());
    pub_grid_ = create_publisher<nav_msgs::msg::OccupancyGrid>("vio/map_2d", rclcpp::QoS(1).transient_local());
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / cloud_rate_), std::bind(&Mapper::publishCloud, this));
    timer2_ = create_wall_timer(std::chrono::duration<double>(1.0 / grid_rate_), std::bind(&Mapper::publishGrid, this));
    stats_ = create_wall_timer(std::chrono::seconds(10), [this]() {
      RCLCPP_INFO(get_logger(), "frames used %d, skipped (vio not OK %d, fast rotation %d, no tf %d), voxels %zu",
                  used_, skip_vio_, skip_w_, skip_tf_, voxels_.size()); });
  }

private:
  void onInfo(const sensor_msgs::msg::CameraInfo::SharedPtr m) { fx_ = m->k[0]; fy_ = m->k[4]; cx_ = m->k[2]; cy_ = m->k[5]; have_info_ = true; }
  static inline int64_t key(int x, int y, int z) { return ((int64_t)(x + 1048576) << 42) | ((int64_t)(y + 1048576) << 21) | (int64_t)(z + 1048576); }

  void onDepth(const sensor_msgs::msg::Image::SharedPtr m) {
    if (!have_info_ || m->encoding != "16UC1") return;
    double t = m->header.stamp.sec + m->header.stamp.nanosec * 1e-9;
    if (t - last_t_ < 1.0 / max_rate_) return;
    if (require_ok_ && !vio_ok_) { skip_vio_++; return; }
    if (wmag_ > max_w_) { skip_w_++; return; }
    geometry_msgs::msg::TransformStamped T, B;
    try {
      T = tfb_.lookupTransform(fixed_, m->header.frame_id, m->header.stamp, rclcpp::Duration::from_seconds(0.05));
      B = tfb_.lookupTransform(fixed_, base_, m->header.stamp, rclcpp::Duration::from_seconds(0.05));
    } catch (const std::exception &) { skip_tf_++; return; }
    last_t_ = t; used_++;
    // IR image with the identical hardware stamp (depth is computed on the infra1 grid)
    // (exact stamp in normal mode; nearest clean frame within 20 ms when the emitter alternates)
    const uint8_t *ir = nullptr;
    double best = 0.020;
    for (auto &im : ir_) {
      if (im->width != m->width || im->height != m->height || im->encoding != "mono8") continue;
      double dt = std::fabs(im->header.stamp.sec + im->header.stamp.nanosec * 1e-9 - t);
      if (dt <= best) { best = dt; ir = im->data.data(); }
    }
    Eigen::Vector3d tr(T.transform.translation.x, T.transform.translation.y, T.transform.translation.z);
    Eigen::Matrix3d R = Eigen::Quaterniond(T.transform.rotation.w, T.transform.rotation.x, T.transform.rotation.y, T.transform.rotation.z).toRotationMatrix();
    double bz = B.transform.translation.z, sx = tr.x(), sy = tr.y();
    const uint16_t *d = reinterpret_cast<const uint16_t *>(m->data.data());
    const int w = m->width, h = m->height, s = stride_;
    for (int v = s; v < h - s; v += s) {
      for (int u = s; u < w - s; u += s) {
        uint16_t raw = d[v * w + u];
        if (!raw) continue;
        double z = raw * 0.001;
        if (z < zmin_ || z > zmax_) continue;
        // flying-pixel / edge rejection: all 4 neighbours (at stride) must be valid and close in depth
        const uint16_t nb[4] = {d[v * w + u + s], d[v * w + u - s], d[(v + s) * w + u], d[(v - s) * w + u]};
        bool ok = true;
        for (uint16_t q : nb) if (!q || std::fabs(q * 0.001 - z) > edge_rel_ * z) { ok = false; break; }
        if (!ok) continue;
        Eigen::Vector3d pw = R * Eigen::Vector3d((u - cx_) * z / fx_, (v - cy_) * z / fy_, z) + tr;
        int64_t k = key((int)std::floor(pw.x() / vox_), (int)std::floor(pw.y() / vox_), (int)std::floor(pw.z() / vox_));
        auto it = voxels_.find(k);
        if (it == voxels_.end()) {
          if ((int)voxels_.size() >= max_vox_) continue;
          it = voxels_.emplace(k, Vox{}).first;
        }
        Vox &c = it->second;
        float a = 1.0f / (float)std::min<int>(c.hits + 1, 20);   // running mean, then slow EMA
        c.p += a * (pw.cast<float>() - c.p);
        c.i += a * ((ir ? ir[v * w + u] : 128) - c.i);
        if (c.hits < 65535) c.hits++;
        double hrel = pw.z() - bz;
        if (hrel >= hmin_ && hrel <= hmax_) ray2d(sx, sy, pw.x(), pw.y());
      }
    }
  }

  bool cell(double x, double y, int &ix, int &iy) const {
    ix = (int)std::floor(x / res_) + n_ / 2; iy = (int)std::floor(y / res_) + n_ / 2;
    return ix >= 0 && iy >= 0 && ix < n_ && iy < n_;
  }

  void ray2d(double x0, double y0, double x1, double y1) {
    int a, b, c, d;
    if (!cell(x0, y0, a, b) || !cell(x1, y1, c, d)) return;
    int dx = std::abs(c - a), dy = -std::abs(d - b), sx = a < c ? 1 : -1, sy = b < d ? 1 : -1, err = dx + dy;
    while (!(a == c && b == d)) {
      int8_t &l = logodds_[(size_t)b * n_ + a];
      if (l > -20) l -= 1;
      int e2 = 2 * err;
      if (e2 >= dy) { err += dy; a += sx; }
      if (e2 <= dx) { err += dx; b += sy; }
    }
    int8_t &l = logodds_[(size_t)d * n_ + c];
    l = (int8_t)std::min<int>(100, l + 4);
  }

  void publishCloud() {
    if (pub_cloud_->get_subscription_count() == 0) return;
    sensor_msgs::msg::PointCloud2 pc;
    pc.header.frame_id = fixed_; pc.header.stamp = now();
    pc.height = 1; pc.is_bigendian = false; pc.is_dense = true; pc.point_step = 16;
    pc.fields.resize(4);
    const char *names[4] = {"x", "y", "z", "intensity"};
    for (int i = 0; i < 4; i++) { pc.fields[i].name = names[i]; pc.fields[i].offset = 4 * i; pc.fields[i].datatype = 7; pc.fields[i].count = 1; }
    pc.data.resize(voxels_.size() * 16);
    uint32_t n = 0;
    for (auto &kv : voxels_) {
      if (kv.second.hits < min_hits_) continue;
      float row[4] = {kv.second.p.x(), kv.second.p.y(), kv.second.p.z(), kv.second.i};
      std::memcpy(&pc.data[(size_t)n * 16], row, 16); n++;
    }
    pc.data.resize((size_t)n * 16);
    pc.width = n; pc.row_step = n * 16;
    pub_cloud_->publish(pc);
  }

  void publishGrid() {
    if (pub_grid_->get_subscription_count() == 0) return;
    nav_msgs::msg::OccupancyGrid g;
    g.header.frame_id = fixed_; g.header.stamp = now();
    g.info.resolution = res_; g.info.width = n_; g.info.height = n_;
    g.info.origin.position.x = -(n_ / 2) * res_; g.info.origin.position.y = -(n_ / 2) * res_; g.info.origin.orientation.w = 1.0;
    g.data.resize((size_t)n_ * n_);
    for (size_t i = 0; i < g.data.size(); i++) { int8_t l = logodds_[i]; g.data[i] = l == 0 ? -1 : (l > 8 ? 100 : (l < -2 ? 0 : -1)); }
    pub_grid_->publish(g);
  }

  struct Vox { Eigen::Vector3f p = Eigen::Vector3f::Zero(); float i = 0; uint16_t hits = 0; };
  std::string depth_topic_, info_topic_, ir_topic_, fixed_, base_;
  int stride_, min_hits_, n_, max_vox_;
  double max_rate_, zmin_, zmax_, edge_rel_, max_w_, vox_, cloud_rate_, grid_rate_, res_, gsize_, hmin_, hmax_;
  bool require_ok_, vio_ok_ = false, have_info_ = false;
  double fx_ = 0, fy_ = 0, cx_ = 0, cy_ = 0, last_t_ = 0, wmag_ = 0;
  int used_ = 0, skip_vio_ = 0, skip_w_ = 0, skip_tf_ = 0;
  std::unordered_map<int64_t, Vox> voxels_;
  std::vector<int8_t> logodds_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> ir_;
  tf2_ros::Buffer tfb_; tf2_ros::TransformListener tfl_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_, sub_ir_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_status_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr pub_grid_;
  rclcpp::TimerBase::SharedPtr timer_, timer2_, stats_;
};

int main(int argc, char **argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<Mapper>()); rclcpp::shutdown(); return 0; }
