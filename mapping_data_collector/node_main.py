import rclpy
from rclpy.executors import MultiThreadedExecutor

from mapping_data_collector.waypoint_executor_node import MappingDataCollectorNode


def main(args=None):
    rclpy.init(args=args)
    node = MappingDataCollectorNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        executor.remove_node(node)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
