#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <m-detector/DynObjFilter.h>
#include <Eigen/Geometry>

#include <atomic>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <thread>

namespace {

struct StampedOdom {
  M3D rot = M3D::Identity();
  V3D pos = V3D::Zero();
  double time = 0.0;
};

struct PendingFrame {
  PointCloudXYZI::Ptr cloud;
  StampedOdom odom;
  double pc_time = 0.0;
};

constexpr size_t kMaxOdomBuffer = 30;
constexpr double kMaxSyncDeltaSec = 0.05;

}  // namespace

class DynFilterRos2Node : public rclcpp::Node {
 public:
  DynFilterRos2Node() : Node("dynfilter_odom_ros2"), dyn_obj_filter_(std::make_shared<DynObjFilter>()) {
    points_topic_ = this->declare_parameter<std::string>("dyn_obj.points_topic", "/cloud_undistort_imu");
    odom_topic_ = this->declare_parameter<std::string>("dyn_obj.odom_topic", "/odom_imu_at_scan");
    out_folder_ = this->declare_parameter<std::string>("dyn_obj.out_file", "");
    out_folder_origin_ = this->declare_parameter<std::string>("dyn_obj.out_file_origin", "");

    dyn_obj_filter_->init(*this);

    pub_pcl_dyn_extend_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/frame_out", 10);
    pub_pcl_dyn_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/point_out", 10);
    pub_pcl_std_ =
        this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/std_points", 10);

    sub_points_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        points_topic_, rclcpp::SensorDataQoS(),
        std::bind(&DynFilterRos2Node::pointsCallback, this, std::placeholders::_1));

    sub_odom_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(50),
        std::bind(&DynFilterRos2Node::odomCallback, this, std::placeholders::_1));

    worker_ = std::thread(&DynFilterRos2Node::workerLoop, this);

    RCLCPP_INFO(this->get_logger(), "dynfilter_odom_ros2 started. points_topic=%s odom_topic=%s",
                points_topic_.c_str(), odom_topic_.c_str());
  }

  ~DynFilterRos2Node() override {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      shutdown_ = true;
    }
    queue_cv_.notify_all();
    if (worker_.joinable()) {
      worker_.join();
    }
  }

 private:
  void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    StampedOdom sample;
    sample.time = rclcpp::Time(msg->header.stamp).seconds();
    const auto &orientation = msg->pose.pose.orientation;
    Eigen::Quaterniond cur_q(orientation.w, orientation.x, orientation.y, orientation.z);
    sample.rot = cur_q.toRotationMatrix();
    sample.pos << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;

    std::lock_guard<std::mutex> lock(odom_mutex_);
    odom_buffer_.push_back(sample);
    while (odom_buffer_.size() > kMaxOdomBuffer) {
      odom_buffer_.pop_front();
    }
  }

  bool popMatchingOdom(double pc_time, StampedOdom &matched) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (odom_buffer_.empty()) {
      return false;
    }

    size_t best_idx = 0;
    double best_diff = std::abs(odom_buffer_[0].time - pc_time);
    for (size_t i = 1; i < odom_buffer_.size(); ++i) {
      const double diff = std::abs(odom_buffer_[i].time - pc_time);
      if (diff < best_diff) {
        best_diff = diff;
        best_idx = i;
      }
    }

    if (best_diff > kMaxSyncDeltaSec) {
      return false;
    }

    matched = odom_buffer_[best_idx];
    odom_buffer_.erase(odom_buffer_.begin(), odom_buffer_.begin() + static_cast<std::ptrdiff_t>(best_idx + 1));
    return true;
  }

  void pointsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    StampedOdom matched_odom;
    const double pc_time = rclcpp::Time(msg->header.stamp).seconds();
    if (!popMatchingOdom(pc_time, matched_odom)) {
      return;
    }

    PendingFrame frame;
    frame.cloud.reset(new PointCloudXYZI());
    pcl::fromROSMsg(*msg, *frame.cloud);
    frame.odom = matched_odom;
    frame.pc_time = pc_time;

    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (pending_frame_) {
        dropped_frames_++;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "Drop stale frame while processing (total dropped: %zu).",
                             dropped_frames_);
      }
      pending_frame_ = std::move(frame);
    }
    queue_cv_.notify_one();
  }

  void workerLoop() {
    while (true) {
      PendingFrame frame;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait(lock, [this] { return shutdown_ || pending_frame_.has_value(); });
        if (shutdown_ && !pending_frame_) {
          return;
        }
        frame = std::move(*pending_frame_);
        pending_frame_.reset();
      }

      std::stringstream ss;
      ss << std::setw(6) << std::setfill('0') << cur_frame_;
      const std::string file_name = out_folder_ + ss.str() + ".label";
      const std::string file_name_origin = out_folder_origin_ + ss.str() + ".label";
      if (file_name.length() > 15 || file_name_origin.length() > 15) {
        dyn_obj_filter_->set_path(file_name, file_name_origin);
      }

      dyn_obj_filter_->filter(frame.cloud, frame.odom.rot, frame.odom.pos, frame.pc_time);
      dyn_obj_filter_->publish_dyn(pub_pcl_dyn_, pub_pcl_dyn_extend_, pub_pcl_std_, frame.pc_time);
      ++cur_frame_;
    }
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

  std::deque<StampedOdom> odom_buffer_;
  std::mutex odom_mutex_;

  std::optional<PendingFrame> pending_frame_;
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::thread worker_;
  bool shutdown_{false};
  size_t dropped_frames_{0};

  int cur_frame_ = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynFilterRos2Node>());
  rclcpp::shutdown();
  return 0;
}
