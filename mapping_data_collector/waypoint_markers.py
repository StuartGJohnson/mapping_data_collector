from copy import deepcopy

from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


class WaypointMarkerBuilder:
    """Build persistent RViz markers for selected waypoint points."""

    def __init__(
        self,
        namespace='mapping_data_collector_waypoints',
        sphere_scale=0.25,
        label_z_offset=0.35,
    ):
        self._namespace = namespace
        self._sphere_scale = float(sphere_scale)
        self._label_z_offset = float(label_z_offset)

    def build(self, point_messages, stamp):
        marker_array = MarkerArray()
        points_by_frame = {}

        for index, point_msg in enumerate(point_messages):
            marker_array.markers.append(self._build_sphere(index, point_msg, stamp))
            marker_array.markers.append(self._build_label(index, point_msg, stamp))
            points_by_frame.setdefault(point_msg.header.frame_id, []).append(point_msg.point)

        line_id = len(point_messages) * 2
        for frame_id, points in points_by_frame.items():
            if len(points) > 1:
                marker_array.markers.append(
                    self._build_line_strip(line_id, frame_id, points, stamp)
                )
                line_id += 1

        return marker_array

    def build_delete_all(self, frame_id, stamp):
        marker_array = MarkerArray()
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = stamp
        marker.ns = self._namespace
        marker.action = Marker.DELETEALL
        marker_array.markers.append(marker)
        return marker_array

    def _build_sphere(self, index, point_msg, stamp):
        marker = self._base_marker(index * 2, Marker.SPHERE, point_msg.header.frame_id, stamp)
        marker.pose.position = deepcopy(point_msg.point)
        marker.pose.orientation.w = 1.0
        marker.scale.x = self._sphere_scale
        marker.scale.y = self._sphere_scale
        marker.scale.z = self._sphere_scale
        marker.color.r = 0.1
        marker.color.g = 0.55
        marker.color.b = 1.0
        marker.color.a = 0.9
        return marker

    def _build_label(self, index, point_msg, stamp):
        marker = self._base_marker(
            index * 2 + 1,
            Marker.TEXT_VIEW_FACING,
            point_msg.header.frame_id,
            stamp,
        )
        marker.pose.position = deepcopy(point_msg.point)
        marker.pose.position.z += self._label_z_offset
        marker.pose.orientation.w = 1.0
        marker.scale.z = self._sphere_scale * 1.4
        marker.color.r = 1.0
        marker.color.g = 1.0
        marker.color.b = 1.0
        marker.color.a = 1.0
        marker.text = str(index + 1)
        return marker

    def _build_line_strip(self, marker_id, frame_id, points, stamp):
        marker = self._base_marker(marker_id, Marker.LINE_STRIP, frame_id, stamp)
        marker.pose.orientation.w = 1.0
        marker.scale.x = self._sphere_scale * 0.35
        marker.color.r = 0.0
        marker.color.g = 0.85
        marker.color.b = 0.65
        marker.color.a = 0.85
        marker.points = [self._copy_point(point) for point in points]
        return marker

    def _base_marker(self, marker_id, marker_type, frame_id, stamp):
        marker = Marker()
        marker.header.frame_id = frame_id
        marker.header.stamp = stamp
        marker.ns = self._namespace
        marker.id = marker_id
        marker.type = marker_type
        marker.action = Marker.ADD
        marker.lifetime.sec = 0
        marker.frame_locked = False
        return marker

    @staticmethod
    def _copy_point(point):
        copied = Point()
        copied.x = point.x
        copied.y = point.y
        copied.z = point.z
        return copied
