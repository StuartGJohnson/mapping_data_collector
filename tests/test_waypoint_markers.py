import unittest

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PointStamped
from visualization_msgs.msg import Marker

from mapping_data_collector.waypoint_markers import WaypointMarkerBuilder


class TestWaypointMarkerBuilder(unittest.TestCase):

    def test_builds_persistent_sphere_label_and_line_markers(self):
        points = [
            self._point(1.0, 2.0),
            self._point(3.0, 4.0),
        ]
        builder = WaypointMarkerBuilder(sphere_scale=0.5)

        marker_array = builder.build(points, Time(sec=12))

        self.assertEqual(len(marker_array.markers), 5)
        self.assertEqual(marker_array.markers[0].type, Marker.SPHERE)
        self.assertEqual(marker_array.markers[1].type, Marker.TEXT_VIEW_FACING)
        self.assertEqual(marker_array.markers[1].text, '1')
        self.assertEqual(marker_array.markers[4].type, Marker.LINE_STRIP)
        self.assertEqual(len(marker_array.markers[4].points), 2)
        for marker in marker_array.markers:
            self.assertEqual(marker.action, Marker.ADD)
            self.assertEqual(marker.lifetime.sec, 0)
            self.assertEqual(marker.header.frame_id, 'map')

    def test_build_delete_all_marker(self):
        builder = WaypointMarkerBuilder()

        marker_array = builder.build_delete_all('map', Time(sec=12))

        self.assertEqual(len(marker_array.markers), 1)
        self.assertEqual(marker_array.markers[0].action, Marker.DELETEALL)
        self.assertEqual(marker_array.markers[0].header.frame_id, 'map')

    @staticmethod
    def _point(x, y):
        point = PointStamped()
        point.header.frame_id = 'map'
        point.point.x = x
        point.point.y = y
        return point


if __name__ == '__main__':
    unittest.main()
