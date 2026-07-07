#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <deque>
#include <memory>
#include <Eigen/Core>

using PointType = pcl::PointXYZI;
using PointCloudXYZI = pcl::PointCloud<PointType>;
using M3D = Eigen::Matrix3d;
using V3D = Eigen::Vector3d;

class DynFilterRos2Node : public rclcpp::Node {
 public:
  DynFilterRos2Node() : Node("dynfilter_odom_ros2") {
    points_topic_ = this->declare_parameter<std::string>("dyn_obj.points_topic", "/points");
    odom_topic_ = this->declare_parameter<std::string>("dyn_obj.odom_topic", "/odom");

    pub_points_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/point_out", 10);

    sub_points_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        points_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DynFilterRos2Node::pointsCallback, this, std::placeholders::_1));

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, 100,
        std::bind(&DynFilterRos2Node::odomCallback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&DynFilterRos2Node::timerCallback, this));

    RCLCPP_INFO(this->get_logger(), "dynfilter_odom_ros2 started. points_topic=%s odom_topic=%s",
                points_topic_.c_str(), odom_topic_.c_str());
  }

 private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    cur_pos_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
    buffer_times_.push_back(rclcpp::Time(msg->header.stamp).seconds());
    buffer_rots_.push_back(M3D::Identity());
    buffer_poss_.push_back(cur_pos_);
  }

  void pointsCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    auto cloud = std::make_shared<PointCloudXYZI>();
    pcl::fromROSMsg(*msg, *cloud);
    buffer_pcs_.push_back(cloud);
  }

  void timerCallback() {
    if (buffer_pcs_.empty() || buffer_poss_.empty() || buffer_rots_.empty() || buffer_times_.empty()) {
      return;
    }

    auto cloud = buffer_pcs_.front();
    buffer_pcs_.pop_front();
    buffer_rots_.pop_front();
    buffer_poss_.pop_front();
    auto stamp = buffer_times_.front();
    buffer_times_.pop_front();

    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(*cloud, out);
    out.header.frame_id = "map";
    out.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp * 1e9));
    pub_points_->publish(out);
  }

  std::string points_topic_;
  std::string odom_topic_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_points_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_points_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::deque<M3D> buffer_rots_;
  std::deque<V3D> buffer_poss_;
  std::deque<double> buffer_times_;
  std::deque<std::shared_ptr<PointCloudXYZI>> buffer_pcs_;
  V3D cur_pos_ = V3D::Zero();
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynFilterRos2Node>());
  rclcpp::shutdown();
  return 0;
}
