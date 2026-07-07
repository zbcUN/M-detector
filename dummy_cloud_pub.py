#!/usr/bin/python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
import struct

class DummyCloudPub(Node):
    def __init__(self):
        super().__init__('dummy_cloud_pub')
        self.pub = self.create_publisher(PointCloud2, '/dummy_cloud', 10)
        self.timer = self.create_timer(0.1, self.tick)

    def tick(self):
        msg = PointCloud2()
        msg.header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        msg.height = 1
        msg.width = 1
        msg.point_step = 16
        msg.row_step = 16
        msg.is_dense = True
        msg.is_bigendian = False
        msg.data = struct.pack('ffff', 1.0, 2.0, 3.0, 4.0)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = DummyCloudPub()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
