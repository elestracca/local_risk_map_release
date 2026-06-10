#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from nav2_msgs.msg import SpeedLimit
from rclpy.qos import QoSProfile

class SpeedAdapterNode(Node):
    def __init__(self):
        super().__init__('speed_adapter_node')
        
        self.declare_parameter('input_topic', '/darko/speedfilter')
        self.declare_parameter('output_topic', '/speed_limit')

        input_topic = self.get_parameter('input_topic').get_parameter_value().string_value
        output_topic = self.get_parameter('output_topic').get_parameter_value().string_value

        self.subscription = self.create_subscription(
            Float32MultiArray,
            input_topic,
            self.listener_callback,
            10)
            
        self.publisher_ = self.create_publisher(SpeedLimit, output_topic, 10)
        
        self.get_logger().info(f'SpeedAdapterNode started. Subscribing to {input_topic}, publishing to {output_topic}')

    def listener_callback(self, msg):
        if len(msg.data) >= 1:
            v_limit = msg.data[0]
            # w_limit = msg.data[1] if len(msg.data) > 1 else 1.0 # Not used by standard MPPI SpeedLimit

            limit_msg = SpeedLimit()
            limit_msg.header.stamp = self.get_clock().now().to_msg()
            limit_msg.header.frame_id = "darko/base_link" # or odom/map
            limit_msg.percentage = False
            limit_msg.speed_limit = float(v_limit)
            
            self.publisher_.publish(limit_msg)
            # self.get_logger().info(f'Published SpeedLimit: {v_limit}')

def main(args=None):
    rclpy.init(args=args)
    node = SpeedAdapterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
