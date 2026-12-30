// /tf -> /tf_nav: the newest pose of every frame, at most rate_hz (by header stamp). vio_guard's /tf (~399 Hz) itself is untouched.
// The planners, voa, perception and px4_bridge are Python and act at 2-20 Hz, but each had to unpack all ~399 messages/s. mapping_node keeps the full /tf (it needs the pose at the image stamp).
#include <string>
#include <unordered_map>
#include <rclcpp/rclcpp.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
using tf2_msgs::msg::TFMessage;

class TfRelay : public rclcpp::Node {
public:
  TfRelay() : Node("tf_relay") {
    period_ns_ = static_cast<int64_t>(1e9 / declare_parameter("rate_hz", 100.0));
    pub_ = create_publisher<TFMessage>("/tf_nav", rclcpp::QoS(100));
    sub_ = create_subscription<TFMessage>("/tf", rclcpp::QoS(100), [this](TFMessage::ConstSharedPtr m) {
      TFMessage o;
      for (const auto & t : m->transforms) {
        const int64_t ns = rclcpp::Time(t.header.stamp).nanoseconds();
        auto it = last_.find(t.child_frame_id);
        if (it != last_.end() && ns >= it->second && ns - it->second < period_ns_ - 200000) continue;      // 0.2 ms tolerance; a stamp that goes back (clock reset) passes
        last_[t.child_frame_id] = ns; o.transforms.push_back(t);
      }
      if (!o.transforms.empty()) pub_->publish(o);
    });
  }
private:
  int64_t period_ns_;
  std::unordered_map<std::string, int64_t> last_;
  rclcpp::Publisher<TFMessage>::SharedPtr pub_;
  rclcpp::Subscription<TFMessage>::SharedPtr sub_;
};

int main(int argc, char ** argv) { rclcpp::init(argc, argv); rclcpp::spin(std::make_shared<TfRelay>()); rclcpp::shutdown(); return 0; }
