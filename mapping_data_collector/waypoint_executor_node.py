from copy import deepcopy
from pathlib import Path
from threading import Event
from threading import Lock

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PointStamped
from nav2_msgs.action import FollowWaypoints, NavigateToPose, Wait
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import MarkerArray

from mapping_data_collector.data_collector import RosbagWaypointDataCollector
from mapping_data_collector.topic_config import load_topic_specs
from mapping_data_collector.waypoint_markers import WaypointMarkerBuilder
from mapping_data_collector.waypoint_queue import WaypointQueue


class MappingDataCollectorNode(Node):
    """Action server that executes queued RViz waypoints and bags data at each stop."""

    def __init__(self):
        super().__init__('mapping_data_collector')

        self.declare_parameter('clicked_point_topic', '/clicked_point')
        self.declare_parameter('execute_action_name', '/execute_waypoints')
        self.declare_parameter('reset_action_name', '/reset_waypoints')
        self.declare_parameter('navigate_to_pose_action_name', '/navigate_to_pose')
        self.declare_parameter(
            'waypoint_marker_topic',
            '/mapping_data_collector/waypoint_markers',
        )
        self.declare_parameter('waypoint_marker_scale', 0.25)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('topic_config_file', '')
        self.declare_parameter(
            'output_bag_directory',
            str(Path.home() / 'mapping_data_collector_data'),
        )
        self.declare_parameter('data_collection_timeout_sec', 10.0)
        self.declare_parameter('navigation_timeout_sec', 300.0)
        self.declare_parameter('scan_sample_count', 5)
        self.declare_parameter('bag_storage_id', 'mcap')

        self._map_frame = self.get_parameter('map_frame').value
        self._waypoint_queue = WaypointQueue(default_frame_id=self._map_frame)
        self._execution_state_lock = Lock()
        self._next_waypoint_index = 0
        self._displayed_waypoints = []
        self._displayed_waypoints_lock = Lock()
        self._marker_builder = WaypointMarkerBuilder(
            sphere_scale=self.get_parameter('waypoint_marker_scale').value,
        )
        self._waypoint_marker_pub = self.create_publisher(
            MarkerArray,
            self.get_parameter('waypoint_marker_topic').value,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        clicked_point_topic = self.get_parameter('clicked_point_topic').value
        self._clicked_point_sub = self.create_subscription(
            PointStamped,
            clicked_point_topic,
            self._clicked_point_callback,
            10,
            callback_group=ReentrantCallbackGroup(),
        )

        self._navigation_group = MutuallyExclusiveCallbackGroup()
        self._navigate_client = ActionClient(
            self,
            NavigateToPose,
            self.get_parameter('navigate_to_pose_action_name').value,
            callback_group=self._navigation_group,
        )

        self._collector = self._make_collector()
        self._navigation_timeout_sec = float(
            self.get_parameter('navigation_timeout_sec').value
        )
        self._execute_action_server = ActionServer(
            self,
            FollowWaypoints,
            self.get_parameter('execute_action_name').value,
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )
        self._reset_action_server = ActionServer(
            self,
            Wait,
            self.get_parameter('reset_action_name').value,
            execute_callback=self._reset_callback,
            goal_callback=lambda _goal_request: GoalResponse.ACCEPT,
            cancel_callback=self._cancel_callback,
            callback_group=ReentrantCallbackGroup(),
        )

    @property
    def waypoint_queue(self):
        return self._waypoint_queue

    def _make_collector(self):
        config_file = self.get_parameter('topic_config_file').value
        if not config_file:
            raise ValueError('Parameter topic_config_file must point to a topic YAML file')

        topic_specs = load_topic_specs(
            config_file,
            scan_sample_count=self.get_parameter('scan_sample_count').value,
        )
        return RosbagWaypointDataCollector(
            self,
            topic_specs,
            output_directory=self.get_parameter('output_bag_directory').value,
            storage_id=self.get_parameter('bag_storage_id').value,
            timeout_sec=self.get_parameter('data_collection_timeout_sec').value,
        )

    def _clicked_point_callback(self, msg):
        self._waypoint_queue.append_point(msg)
        self._append_displayed_waypoint(msg)
        self.get_logger().info(
            f'Queued waypoint {len(self._waypoint_queue)} '
            f'({msg.point.x:.3f}, {msg.point.y:.3f}, {msg.point.z:.3f}) '
            f'in frame "{msg.header.frame_id}"'
        )

    def _append_displayed_waypoint(self, msg):
        display_msg = deepcopy(msg)
        if not display_msg.header.frame_id:
            display_msg.header.frame_id = self._map_frame

        with self._displayed_waypoints_lock:
            self._displayed_waypoints.append(display_msg)
            displayed_waypoints = list(self._displayed_waypoints)

        marker_array = self._marker_builder.build(
            displayed_waypoints,
            self.get_clock().now().to_msg(),
        )
        self._waypoint_marker_pub.publish(marker_array)

    def _goal_callback(self, goal_request):
        if goal_request.poses or len(self._waypoint_queue) > 0:
            return GoalResponse.ACCEPT
        self.get_logger().warning('Rejecting waypoint execution request with no waypoints')
        return GoalResponse.REJECT

    def _cancel_callback(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _reset_callback(self, goal_handle):
        with self._execution_state_lock:
            self._waypoint_queue.clear()
            self._collector.reset_session()
            self._next_waypoint_index = 0
            self._clear_displayed_waypoints()

            self.get_logger().info(
                'Reset waypoint dataset state; '
                'next execution will create a new session directory'
            )
        goal_handle.succeed()
        return Wait.Result()

    def _clear_displayed_waypoints(self):
        with self._displayed_waypoints_lock:
            self._displayed_waypoints = []

        marker_array = self._marker_builder.build_delete_all(
            self._map_frame,
            self.get_clock().now().to_msg(),
        )
        self._waypoint_marker_pub.publish(marker_array)

    def _execute_callback(self, goal_handle):
        with self._execution_state_lock:
            return self._execute_callback_locked(goal_handle)

    def _execute_callback_locked(self, goal_handle):
        poses = list(goal_handle.request.poses)
        if poses:
            self.get_logger().info(f'Executing {len(poses)} waypoints from action goal')
        else:
            poses = self._waypoint_queue.pop_all_as_poses()
            self.get_logger().info(f'Executing {len(poses)} queued RViz waypoints')

        result = FollowWaypoints.Result()
        feedback = FollowWaypoints.Feedback()

        if not self._navigate_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error('NavigateToPose action server is not available')
            result.missed_waypoints = list(range(len(poses)))
            goal_handle.abort()
            return result

        session_directory = self._collector.ensure_session()
        self.get_logger().info(f'Writing waypoint bags under {session_directory}')

        for relative_index, pose in enumerate(poses):
            waypoint_index = self._next_waypoint_index
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                result.missed_waypoints = list(range(relative_index, len(poses)))
                return result

            feedback.current_waypoint = relative_index
            goal_handle.publish_feedback(feedback)

            if not self._navigate_to_pose(pose):
                self.get_logger().error(f'Navigation failed for waypoint {waypoint_index}')
                result.missed_waypoints.append(relative_index)
                self._next_waypoint_index += 1
                continue

            bag_uri = self._collector.collect_waypoint(waypoint_index)
            self.get_logger().info(f'Collected waypoint {waypoint_index} data in {bag_uri}')
            self._next_waypoint_index += 1

        goal_handle.succeed()
        return result

    def _navigate_to_pose(self, pose):
        nav_goal = NavigateToPose.Goal()
        nav_goal.pose = deepcopy(pose)
        nav_goal.pose.header.stamp = self.get_clock().now().to_msg()

        send_future = self._navigate_client.send_goal_async(nav_goal)
        nav_goal_handle = self._wait_for_future(send_future, timeout_sec=10.0)
        if nav_goal_handle is None or not nav_goal_handle.accepted:
            return False

        result_future = nav_goal_handle.get_result_async()
        result = self._wait_for_future(
            result_future,
            timeout_sec=self._navigation_timeout_sec,
        )
        return result is not None and result.status == GoalStatus.STATUS_SUCCEEDED

    @staticmethod
    def _wait_for_future(future, timeout_sec=None):
        complete = Event()
        future.add_done_callback(lambda _future: complete.set())
        if not complete.wait(timeout=timeout_sec):
            return None
        return future.result()


def make_default_config_path(package_share_directory):
    return str(Path(package_share_directory) / 'config' / 'standard_topics.yaml')
