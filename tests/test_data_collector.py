from datetime import datetime
from pathlib import Path
import tempfile
import unittest

from mapping_data_collector.data_collector import TimestampedWaypointDirectory


class TestTimestampedWaypointDirectory(unittest.TestCase):

    def test_create_session_directory_uses_expected_name(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            directory_manager = TimestampedWaypointDirectory(
                temp_dir,
                now=lambda: datetime(2026, 5, 20, 14, 30, 5),
            )

            session_directory = directory_manager.create_session_directory()

            self.assertTrue(session_directory.is_dir())
            self.assertEqual(session_directory.name, 'mdc_20260520_143005')
            self.assertEqual(session_directory.parent, Path(temp_dir))


if __name__ == '__main__':
    unittest.main()
