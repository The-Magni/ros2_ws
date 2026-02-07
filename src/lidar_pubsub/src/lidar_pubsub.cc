#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <memory>
#include <rclcpp/publisher.hpp>
#include <rclcpp/qos.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_field.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
using std::placeholders::_1;

class PointCloudSubscriber : public rclcpp::Node
{
  public:
    PointCloudSubscriber()
    : Node("minimal_subscriber")
    {
      subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/points", rclcpp::SensorDataQoS(), std::bind(&PointCloudSubscriber::topic_callback, this, _1));
      publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/output_points", rclcpp::SensorDataQoS()
      );

    }

  private:
    sensor_msgs::msg::PointCloud2 addTimeField(const sensor_msgs::msg::PointCloud2 &input) const
    {
        sensor_msgs::msg::PointCloud2 output;
        output.header = input.header;
        output.height = input.height;
        output.width = input.width;
        output.is_bigendian = input.is_bigendian;
        output.is_dense = input.is_dense;

        output.fields = input.fields;
        sensor_msgs::msg::PointField time_field;
        time_field.name = "time";
        time_field.offset = input.point_step;
        time_field.datatype = sensor_msgs::msg::PointField::FLOAT32;
        time_field.count = 1;

        output.fields.push_back(time_field);

        output.point_step = input.point_step + sizeof(float);
        output.row_step = output.point_step * output.width;
        output.data.resize(output.row_step * output.height);

        for (size_t i = 0; i < input.width * input.height; i++) {
            const uint8_t *src = &input.data[i * input.point_step];
            uint8_t *dst = &output.data[i * output.point_step];
            std::memcpy(dst, src, input.point_step);
            float t = 0.0f;
            std::memcpy(dst + time_field.offset, &t, sizeof(float));
        }
        return output;
    }

    void topic_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) const
    {
        sensor_msgs::msg::PointCloud2 out_msg = addTimeField(*msg);
        publisher_->publish(out_msg);
    }

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudSubscriber>());
  rclcpp::shutdown();
  return 0;
}
