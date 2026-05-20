from collections import deque
from copy import deepcopy
from math import atan2, cos, hypot, sin
from threading import Lock

from geometry_msgs.msg import PointStamped, PoseStamped


class WaypointQueue:
    """Thread-safe FIFO queue for RViz-selected map waypoints."""

    def __init__(self, default_frame_id='map'):
        self._default_frame_id = default_frame_id
        self._points = deque()
        self._lock = Lock()

    def append_point(self, point_msg):
        if not isinstance(point_msg, PointStamped):
            raise TypeError('WaypointQueue only accepts geometry_msgs/msg/PointStamped')

        with self._lock:
            self._points.append(deepcopy(point_msg))

    def extend_poses(self, poses):
        with self._lock:
            for pose in poses:
                point = PointStamped()
                point.header = deepcopy(pose.header)
                point.point.x = pose.pose.position.x
                point.point.y = pose.pose.position.y
                point.point.z = pose.pose.position.z
                self._points.append(point)

    def pop_all_as_poses(self):
        with self._lock:
            points = list(self._points)
            self._points.clear()

        return self._points_to_poses(points)

    def snapshot_as_poses(self):
        with self._lock:
            points = list(self._points)

        return self._points_to_poses(points)

    def __len__(self):
        with self._lock:
            return len(self._points)

    def clear(self):
        with self._lock:
            self._points.clear()

    def _points_to_poses(self, points):
        poses = []
        for index, point in enumerate(points):
            yaw = self._yaw_for_point(points, index)
            poses.append(self._point_to_pose(point, yaw))
        return poses

    def _point_to_pose(self, point_msg, yaw):
        pose = PoseStamped()
        pose.header = deepcopy(point_msg.header)
        if not pose.header.frame_id:
            pose.header.frame_id = self._default_frame_id
        pose.pose.position.x = point_msg.point.x
        pose.pose.position.y = point_msg.point.y
        pose.pose.position.z = point_msg.point.z
        pose.pose.orientation.z = sin(yaw / 2.0)
        pose.pose.orientation.w = cos(yaw / 2.0)
        return pose

    @staticmethod
    def _yaw_for_point(points, index):
        if len(points) < 2:
            return 0.0

        if index == 0:
            start = points[0].point
            end = points[1].point
        else:
            start = points[index - 1].point
            end = points[index].point

        dx = end.x - start.x
        dy = end.y - start.y
        if hypot(dx, dy) == 0.0:
            return 0.0
        return atan2(dy, dx)
