#!/usr/bin/python3
import math
import struct
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from std_msgs.msg import Header
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import Odometry


def make_pointcloud2(stamp, frame_id, points):
    fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
        PointField(name='normal_x', offset=16, datatype=PointField.FLOAT32, count=1),
        PointField(name='normal_y', offset=20, datatype=PointField.FLOAT32, count=1),
        PointField(name='normal_z', offset=24, datatype=PointField.FLOAT32, count=1),
        PointField(name='curvature', offset=28, datatype=PointField.FLOAT32, count=1),
    ]
    point_step = 32
    data = bytearray()
    for p in points:
        data.extend(struct.pack('ffffffff', *p))
    msg = PointCloud2()
    msg.header = Header(stamp=stamp, frame_id=frame_id)
    msg.height = 1
    msg.width = len(points)
    msg.fields = fields
    msg.is_bigendian = False
    msg.point_step = point_step
    msg.row_step = point_step * len(points)
    msg.is_dense = True
    msg.data = bytes(data)
    return msg


class TestDataPub(Node):
    def __init__(self):
        super().__init__('m_detector_test_data_pub')
        self.pc_pub = self.create_publisher(PointCloud2, '/cloud_registered_body', 10)
        self.odom_pub = self.create_publisher(Odometry, '/aft_mapped_to_init', 10)
        self.timer = self.create_timer(0.05, self.tick)
        self.t = 0.0

    def tick(self):
        now = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'map'
        odom.pose.pose.orientation.w = 1.0
        odom.pose.pose.position.x = 0.1 * math.sin(self.t)
        odom.pose.pose.position.y = 0.0
        odom.pose.pose.position.z = 0.0
        self.odom_pub.publish(odom)

        pts = []
        for i in range(50):
            x = 5.0 + 0.02 * i
            y = -1.0 + 0.04 * (i % 10)
            z = 0.2 * math.sin(i * 0.1)
            intensity = float(i)
            normal_x = 0.0
            normal_y = 0.0
            normal_z = 0.0
            curvature = float(i % 5)
            pts.append((x, y, z, intensity, normal_x, normal_y, normal_z, curvature))
        cloud = make_pointcloud2(now, 'camera_init', pts)
        self.pc_pub.publish(cloud)
        self.t += 0.05


def main():
    rclpy.init()
    node = TestDataPub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
