from pathlib import Path
import tempfile
import unittest

from mapping_data_collector.topic_config import load_topic_specs


class TestTopicConfig(unittest.TestCase):

    def test_load_topic_specs_overrides_scan_count(self):
        with tempfile.TemporaryDirectory() as temp_dir:
            config = Path(temp_dir) / 'topics.yaml'
            config.write_text(
                '\n'.join([
                    'topics:',
                    '  - name: /scan',
                    '    type: sensor_msgs/msg/LaserScan',
                    '    sample_count: 1',
                    '  - name: /odom',
                    '    type: nav_msgs/msg/Odometry',
                ]),
                encoding='utf-8',
            )

            specs = load_topic_specs(Path(config), scan_sample_count=7)

        self.assertEqual(specs[0].name, '/scan')
        self.assertEqual(specs[0].sample_count, 7)
        self.assertEqual(specs[1].name, '/odom')
        self.assertEqual(specs[1].sample_count, 1)


if __name__ == '__main__':
    unittest.main()
