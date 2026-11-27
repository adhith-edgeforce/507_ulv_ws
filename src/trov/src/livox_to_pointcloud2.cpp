// =============================================================================
// livox_to_pointcloud2.cpp
// =============================================================================
// Relay node: subscribes to the Livox driver's CustomMsg stream and republishes
// each scan as a sensor_msgs/PointCloud2, so that PointCloud2 consumers
// (lidar_slam_ros2 mapping, lidar_localization_ros2) can run alongside the
// LIO stack (FAST-LIO / Point-LIO), which consumes the CustomMsg directly.
//
// The output layout is BYTE-IDENTICAL to what the Livox driver emits natively
// in xfer_format=0 mode (LivoxPointXyzrtlt, #pragma pack(1)):
//
//     offset  field       type       notes
//       0     x           FLOAT32
//       4     y           FLOAT32
//       8     z           FLOAT32
//      12     intensity   FLOAT32    (= CustomPoint.reflectivity)
//      16     tag         UINT8
//      17     line        UINT8
//      18     timestamp   FLOAT64    (= timebase + offset_time, nanoseconds)
//     point_step = 26 bytes
//
// This is a pure in-process transform: one subscription, a per-point memcpy,
// one publication. At MID360 rates (~20k pts/frame @ 10 Hz) the cost is a few
// MB/s of copying -- well under 1-2% of a core. It does NOT touch the sensor
// or the network, so it is far cheaper and more reliable than a second driver.
// =============================================================================

#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

using livox_ros_driver2::msg::CustomMsg;
using sensor_msgs::msg::PointCloud2;
using sensor_msgs::msg::PointField;

class LivoxToPointCloud2 : public rclcpp::Node
{
public:
  LivoxToPointCloud2()
  : rclcpp::Node("livox_to_pointcloud2")
  {
    input_topic_ = this->declare_parameter<std::string>("input_topic", "/livox/lidar");
    output_topic_ = this->declare_parameter<std::string>("output_topic", "/livox/points");
    // Empty -> keep the frame_id the driver set (normally lidar_link).
    override_frame_id_ = this->declare_parameter<std::string>("frame_id", "");

    const rclcpp::QoS qos = rclcpp::SensorDataQoS();
    pub_ = this->create_publisher<PointCloud2>(output_topic_, qos);
    sub_ = this->create_subscription<CustomMsg>(
      input_topic_, qos,
      std::bind(&LivoxToPointCloud2::callback, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "livox_to_pointcloud2: %s (CustomMsg) -> %s (PointCloud2 XYZ-intensity-tag-line-timestamp)",
      input_topic_.c_str(), output_topic_.c_str());
  }

private:
  // Matches the Livox native LivoxPointXyzrtlt struct (#pragma pack(1)).
  static constexpr uint32_t kPointStep = 26;

  void callback(const CustomMsg::SharedPtr msg)
  {
    PointCloud2 out;
    out.header = msg->header;
    if (!override_frame_id_.empty()) {
      out.header.frame_id = override_frame_id_;
    }

    const uint32_t n = static_cast<uint32_t>(msg->points.size());

    out.height = 1;
    out.width = n;
    out.is_bigendian = false;
    out.is_dense = true;
    out.point_step = kPointStep;
    out.row_step = kPointStep * n;

    out.fields.resize(7);
    auto set_field = [&out](size_t i, const char * name, uint32_t offset, uint8_t datatype) {
      out.fields[i].name = name;
      out.fields[i].offset = offset;
      out.fields[i].datatype = datatype;
      out.fields[i].count = 1;
    };
    set_field(0, "x",         0,  PointField::FLOAT32);
    set_field(1, "y",         4,  PointField::FLOAT32);
    set_field(2, "z",         8,  PointField::FLOAT32);
    set_field(3, "intensity", 12, PointField::FLOAT32);
    set_field(4, "tag",       16, PointField::UINT8);
    set_field(5, "line",      17, PointField::UINT8);
    set_field(6, "timestamp", 18, PointField::FLOAT64);

    out.data.resize(static_cast<size_t>(kPointStep) * n);
    uint8_t * const base = out.data.data();

    for (uint32_t i = 0; i < n; ++i) {
      const auto & p = msg->points[i];
      uint8_t * ptr = base + static_cast<size_t>(i) * kPointStep;

      const float x = p.x;
      const float y = p.y;
      const float z = p.z;
      const float intensity = static_cast<float>(p.reflectivity);
      // Absolute point time in nanoseconds, same convention as the native driver.
      const double timestamp =
        static_cast<double>(msg->timebase + static_cast<uint64_t>(p.offset_time));

      std::memcpy(ptr + 0,  &x, 4);
      std::memcpy(ptr + 4,  &y, 4);
      std::memcpy(ptr + 8,  &z, 4);
      std::memcpy(ptr + 12, &intensity, 4);
      ptr[16] = p.tag;
      ptr[17] = p.line;
      std::memcpy(ptr + 18, &timestamp, 8);
    }

    pub_->publish(out);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string override_frame_id_;
  rclcpp::Publisher<PointCloud2>::SharedPtr pub_;
  rclcpp::Subscription<CustomMsg>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxToPointCloud2>());
  rclcpp::shutdown();
  return 0;
}
