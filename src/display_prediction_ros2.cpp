#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <memory>
#include <dirent.h>

#ifdef LIVOX_ENABLED
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

using namespace std;

class DisplayPredictionRos2Node : public rclcpp::Node {
public:
    DisplayPredictionRos2Node() : Node("display_prediction_ros2") {
        points_topic_ = this->declare_parameter<std::string>("dyn_obj.pc_topic", "/velodyne_points");
        pred_folder_ = this->declare_parameter<std::string>("dyn_obj.pred_file", "");
        frame_id_ = this->declare_parameter<std::string>("dyn_obj.frame_id", "camera_init");

        pub_pointcloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/result_view", 10);
        pub_marker_ = this->create_publisher<visualization_msgs::msg::Marker>("/m_detector/text_view", 10);
        pub_iou_view_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/iou_view", 10);
        pub_static_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/std_points", 10);
        pub_dynamic_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/m_detector/dyn_points", 10);

        sub_pcl_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            points_topic_, rclcpp::SensorDataQoS(),
            std::bind(&DisplayPredictionRos2Node::pointsCallback, this, std::placeholders::_1));

#ifdef LIVOX_ENABLED
        sub_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
            "/livox/lidar", rclcpp::SensorDataQoS(),
            std::bind(&DisplayPredictionRos2Node::livoxCallback, this, std::placeholders::_1));
#endif

        RCLCPP_INFO(this->get_logger(), "display_prediction_ros2 started. pc_topic=%s pred_folder=%s",
                    points_topic_.c_str(), pred_folder_.c_str());
    }

private:
    void processCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr &points_in) {
        sensor_msgs::msg::PointCloud2 pcl_ros_msg;
        pcl::toROSMsg(*points_in, pcl_ros_msg);
        pcl_ros_msg.header.frame_id = frame_id_;
        pcl_ros_msg.header.stamp = this->now();
        pub_pointcloud_->publish(pcl_ros_msg);

        if (pred_folder_.empty()) return;

        std::stringstream sss;
        sss << std::setw(6) << std::setfill('0') << frames_;
        std::string pred_file = pred_folder_ + sss.str() + ".label";
        std::fstream pred_input(pred_file.c_str(), std::ios::in | std::ios::binary);
        if (!pred_input.good()) return;

        auto iou_out = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        auto dynamic_out = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        auto static_out = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        auto points_out = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();

        for (size_t i = 0; i < points_in->points.size(); ++i) {
            pcl::PointXYZI point = points_in->points[i];
            int pred_num = 0;
            pred_input.read((char *)&pred_num, sizeof(int));
            pred_num = pred_num & 0xFFFF;
            point.intensity = (pred_num >= 251) ? 10.0f : 20.0f;
            points_out->push_back(point);
            iou_out->push_back(point);
            if (pred_num >= 251) dynamic_out->push_back(point);
            else static_out->push_back(point);
        }

        sensor_msgs::msg::PointCloud2 iou_msg, dyn_msg, static_msg;
        pcl::toROSMsg(*iou_out, iou_msg);
        pcl::toROSMsg(*dynamic_out, dyn_msg);
        pcl::toROSMsg(*static_out, static_msg);
        iou_msg.header.frame_id = frame_id_;
        dyn_msg.header.frame_id = frame_id_;
        static_msg.header.frame_id = frame_id_;
        auto now = this->now();
        iou_msg.header.stamp = now;
        dyn_msg.header.stamp = now;
        static_msg.header.stamp = now;
        pub_iou_view_->publish(iou_msg);
        pub_dynamic_->publish(dyn_msg);
        pub_static_->publish(static_msg);

        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = frame_id_;
        marker.header.stamp = now;
        marker.ns = "basic_shapes";
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        marker.scale.z = 0.2;
        marker.color.r = 1.0;
        marker.color.a = 1.0;
        if (!points_out->points.empty()) {
            marker.pose.position.x = points_out->points[0].x;
            marker.pose.position.y = points_out->points[0].y;
            marker.pose.position.z = points_out->points[0].z;
        }
        marker.text = "display_prediction_ros2";
        pub_marker_->publish(marker);
        ++frames_;
    }

    void pointsCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg_in) {
        auto points_in = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        pcl::fromROSMsg(*msg_in, *points_in);
        processCloud(points_in);
    }

#ifdef LIVOX_ENABLED
    void livoxCallback(const livox_ros_driver2::msg::CustomMsg::ConstSharedPtr &msg_in) {
        auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZI>>();
        cloud->resize(msg_in->point_num);
        for (uint32_t i = 0; i < msg_in->point_num; ++i) {
            cloud->points[i].x = msg_in->points[i].x;
            cloud->points[i].y = msg_in->points[i].y;
            cloud->points[i].z = msg_in->points[i].z;
        }
        processCloud(cloud);
    }
#endif

    std::string points_topic_;
    std::string pred_folder_;
    std::string frame_id_;
    int frames_ = 0;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pointcloud_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_marker_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_iou_view_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_static_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_dynamic_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_;

#ifdef LIVOX_ENABLED
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_livox_;
#endif
};

int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DisplayPredictionRos2Node>());
    rclcpp::shutdown();
    return 0;
}