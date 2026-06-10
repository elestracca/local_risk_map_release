#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav2_msgs.action import FollowPath
from rclpy.action import ActionServer
from rclpy.executors import SingleThreadedExecutor

class TestGoalHandle(Node):
    def __init__(self):
        super().__init__('test_goal_handle')
        self._action_server = ActionServer(
            self,
            FollowPath,
            'follow_path',
            self.execute_callback
        )

    def execute_callback(self, goal_handle):
        self.get_logger().info('Received goal!')
        # Qui puoi stampare info sul goal handle
        self.get_logger().info(f'Goal handle: {goal_handle}')
        # Simula una computazione
        import time
        time.sleep(1.0)
        goal_handle.succeed()
        result = FollowPath.Result()
        return result

def main(args=None):
    rclpy.init(args=args)
    node = TestGoalHandle()
    executor = SingleThreadedExecutor()
    try:
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

