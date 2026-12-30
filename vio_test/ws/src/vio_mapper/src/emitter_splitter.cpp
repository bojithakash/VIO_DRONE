// Emitter alternation splitter (D435i depth_module.emitter_on_off = true).
// The projector toggles every frame. Projector-OFF IR pairs are clean (no dot pattern) -> VIO.
// Projector-ON depth frames are dense (active stereo) -> mapper. Decision per frame from the driver's metadata
// (frame_emitter_mode / frame_laser_power_mode), matched by hardware timestamp. Images wait <= max_wait for metadata.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <realsense2_camera_msgs/msg/metadata.hpp>
#include <deque>
#include <map>
#include <cstring>

using sensor_msgs::msg::Image;
using Meta = realsense2_camera_msgs::msg::Metadata;

static int64_t ns(const builtin_interfaces::msg::Time &t) { return (int64_t)t.sec * 1000000000LL + t.nanosec; }

static int emitterOn(const std::string &js) {
  for (const char *key : {"\"frame_emitter_mode\":", "\"frame_laser_power_mode\":"}) {
    auto p = js.find(key);
    if (p != std::string::npos) return std::atoi(js.c_str() + p + std::strlen(key)) != 0 ? 1 : 0;
  }
  return -1;
}

class Splitter : public rclcpp::Node {
public:
  Splitter() : Node("emitter_splitter") {
    std::string ns_in = declare_parameter("input_ns", "/camera/camera");
    max_wait_ns_ = (int64_t)(declare_parameter("max_wait", 0.05) * 1e9);
    auto q = rclcpp::SensorDataQoS();
    auto rq = rclcpp::QoS(5).reliable();
    pub_[0] = create_publisher<Image>("/vio/infra1/image_rect_raw", rq);
    pub_[1] = create_publisher<Image>("/vio/infra2/image_rect_raw", rq);
    pub_[2] = create_publisher<Image>("/vio/depth/image_rect_raw", q);
    sub_meta_ = create_subscription<Meta>(ns_in + "/infra1/metadata", rclcpp::QoS(50), [this](Meta::ConstSharedPtr m) {
      int on = emitterOn(m->json_data);
      if (on < 0) return;
      mode_[ns(m->header.stamp)] = on;
      while (mode_.size() > 200) mode_.erase(mode_.begin());
      flush();
    });
    sub_dmeta_ = create_subscription<Meta>(ns_in + "/depth/metadata", rclcpp::QoS(50), [this](Meta::ConstSharedPtr m) {
      int on = emitterOn(m->json_data);
      if (on < 0) return;
      mode_[ns(m->header.stamp)] = on;
      flush();
    });
    const char *topics[3] = {"/infra1/image_rect_raw", "/infra2/image_rect_raw", "/depth/image_rect_raw"};
    for (int i = 0; i < 3; i++)
      sub_[i] = create_subscription<Image>(ns_in + topics[i], q, [this, i](Image::ConstSharedPtr m) { pending_[i].push_back(m); flush(); });
    timer_ = create_wall_timer(std::chrono::seconds(10), [this]() {
      RCLCPP_INFO(get_logger(), "clean IR frames -> VIO: %ld, dotted depth -> map: %ld, dropped dotted IR %ld, clean depth %ld, no metadata %ld",
                  n_ir_, n_depth_, n_drop_ir_, n_drop_depth_, n_nometa_); });
  }

private:
  void flush() {
    int64_t newest = 0;
    for (auto &d : pending_) if (!d.empty()) newest = std::max(newest, ns(d.back()->header.stamp));
    for (int i = 0; i < 3; i++) {
      auto &d = pending_[i];
      while (!d.empty()) {
        int64_t t = ns(d.front()->header.stamp);
        auto it = mode_.find(t);
        if (it == mode_.end()) {
          if (newest - t > max_wait_ns_) { d.pop_front(); n_nometa_++; continue; }  // metadata never came
          break;                                                                    // wait for metadata
        }
        bool on = it->second;
        if (i < 2) { if (!on) { pub_[i]->publish(*d.front()); if (i == 0) n_ir_++; } else if (i == 0) n_drop_ir_++; }
        else { if (on) { pub_[2]->publish(*d.front()); n_depth_++; } else n_drop_depth_++; }
        d.pop_front();
      }
    }
  }
  int64_t max_wait_ns_;
  std::map<int64_t, int> mode_;
  std::deque<Image::ConstSharedPtr> pending_[3];
  rclcpp::Publisher<Image>::SharedPtr pub_[3];
  rclcpp::Subscription<Image>::SharedPtr sub_[3];
  rclcpp::Subscription<Meta>::SharedPtr sub_meta_, sub_dmeta_;
  rclcpp::TimerBase::SharedPtr timer_;
  long n_ir_ = 0, n_depth_ = 0, n_drop_ir_ = 0, n_drop_depth_ = 0, n_nometa_ = 0;
};

int main(int argc, char **argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<Splitter>()); rclcpp::shutdown(); return 0; }
