import unittest

from geometry_msgs.msg import PointStamped

from mapping_data_collector.waypoint_queue import WaypointQueue


class TestWaypointQueue(unittest.TestCase):

    def test_converts_clicked_points_to_identity_yaw_poses(self):
        queue = WaypointQueue(default_frame_id='map')
        point = PointStamped()
        point.header.frame_id = 'map'
        point.point.x = 1.0
        point.point.y = 2.0
        point.point.z = 0.0

        queue.append_point(point)
        poses = queue.pop_all_as_poses()

        self.assertEqual(len(poses), 1)
        self.assertEqual(len(queue), 0)
        self.assertEqual(poses[0].header.frame_id, 'map')
        self.assertEqual(poses[0].pose.position.x, 1.0)
        self.assertEqual(poses[0].pose.position.y, 2.0)
        self.assertEqual(poses[0].pose.orientation.w, 1.0)

    def test_orients_poses_along_straight_line_segments(self):
        queue = WaypointQueue(default_frame_id='map')
        queue.append_point(self._point(0.0, 0.0))
        queue.append_point(self._point(1.0, 0.0))
        queue.append_point(self._point(1.0, 1.0))

        poses = queue.pop_all_as_poses()

        self.assertAlmostEqual(poses[0].pose.orientation.z, 0.0)
        self.assertAlmostEqual(poses[0].pose.orientation.w, 1.0)
        self.assertAlmostEqual(poses[1].pose.orientation.z, 0.0)
        self.assertAlmostEqual(poses[1].pose.orientation.w, 1.0)
        self.assertAlmostEqual(poses[2].pose.orientation.z, 0.70710678)
        self.assertAlmostEqual(poses[2].pose.orientation.w, 0.70710678)

    @staticmethod
    def _point(x, y):
        point = PointStamped()
        point.header.frame_id = 'map'
        point.point.x = x
        point.point.y = y
        return point


if __name__ == '__main__':
    unittest.main()
