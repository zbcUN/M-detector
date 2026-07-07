#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <m-detector/DynObjFilter.h>
#include <Eigen/Geometry>

#include <deque>
#include <iomanip>
#include <memory>
#include <sstream>

class DynFilterRos2Node : public rclcpp::Node {
 public:
  DynFilterRos2Node() : Node("dynfilter_odom_ros2"), dyn_obj_filter_(std::make_shared<DynObjFilter>()) {
    points_topic_ = this->declare_parameter<std::string>("dyn_obj.points_topic", "");
    odom_topic_ = this->declare_parameter<std::string>("dyn_obj.odom_topic", "");
    out_folder_ = this->declare_parameter<std::string>("dyn_obj.out_file", "");
    out_folder_origin_ = this->declare_parameter<std::string>("dyn_obj.out_file_origin", "");

    dyn_obj_filter_->init(*this);

    pub_pcl_dyn_extend_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/frame_out", 10000);
    pub_pcl_dyn_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/point_out", 100000);
    pub_pcl_std_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/std_points", 100000);

    sub_points_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        points_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DynFilterRos2Node::pointsCallback, this, std::placeholders::_1));

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(200000),
        std::bind(&DynFilterRos2Node::odomCallback, this, std::placeholders::_1));

    timer_ = this->create_wall_timer(std::chrono::milliseconds(10),
                                     std::bind(&DynFilterRos2Node::timerCallback, this));

    RCLCPP_INFO(this->get_logger(), "dynfilter_odom_ros2 started. points_topic=%s odom_topic=%s",
                points_topic_.c_str(), odom_topic_.c_str());
  }

 private:
  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    const auto &orientation = msg->pose.pose.orientation;
    Eigen::Quaterniond cur_q(orientation.w, orientation.x, orientation.y, orientation.z);
    cur_rot_ = cur_q.toRotationMatrix();

    cur_pos_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;
    buffer_rots_.push_back(cur_rot_);
    buffer_poss_.push_back(cur_pos_);
    buffer_times_.push_back(rclcpp::Time(msg->header.stamp).seconds());
  }

  void pointsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    PointCloudXYZI::Ptr cloud(new PointCloudXYZI());
    pcl::fromROSMsg(*msg, *cloud);
    buffer_pcs_.push_back(cloud);
  }

  void timerCallback() {
    if (buffer_pcs_.empty() || buffer_poss_.empty() || buffer_rots_.empty() || buffer_times_.empty()) {
      return;
    }

    PointCloudXYZI::Ptr cur_pc = buffer_pcs_.front();
    buffer_pcs_.pop_front();
    const auto cur_rot = buffer_rots_.front();
    buffer_rots_.pop_front();
    const auto cur_pos = buffer_poss_.front();
    buffer_poss_.pop_front();
    const auto cur_time = buffer_times_.front();
    buffer_times_.pop_front();

    std::stringstream ss;
    ss << std::setw(6) << std::setfill('0') << cur_frame_;

    std::string file_name = out_folder_ + ss.str() + ".label";
    std::string file_name_origin = out_folder_origin_ + ss.str() + ".label";

    if (file_name.length() > 15 || file_name_origin.length() > 15) {
      dyn_obj_filter_->set_path(file_name, file_name_origin);
    }

    dyn_obj_filter_->filter(cur_pc, cur_rot, cur_pos, cur_time);
    dyn_obj_filter_->publish_dyn(pub_pcl_dyn_, pub_pcl_dyn_extend_, pub_pcl_std_, cur_time);
    ++cur_frame_;
  }

  std::shared_ptr<DynObjFilter> dyn_obj_filter_;

  std::string points_topic_;
  std::string odom_topic_;
  std::string out_folder_;
  std::string out_folder_origin_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_dyn_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_dyn_extend_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_std_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_points_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_odom_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::deque<M3D> buffer_rots_;
  std::deque<V3D> buffer_poss_;
  std::deque<double> buffer_times_;
  std::deque<PointCloudXYZI::Ptr> buffer_pcs_;

  M3D cur_rot_ = M3D::Identity();
  V3D cur_pos_ = V3D::Zero();
  int cur_frame_ = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynFilterRos2Node>());
  rclcpp::shutdown();
  return 0;
}
