from datetime import datetime
from pathlib import Path
from threading import Event, Lock

from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message

try:
    import rosbag2_py
except ImportError:  # pragma: no cover - depends on ROS installation.
    rosbag2_py = None


class TimestampedWaypointDirectory:
    """Create per-run waypoint output directories below a stable base path."""

    def __init__(self, base_directory, now=None):
        self._base_directory = Path(base_directory).expanduser()
        self._now = now or datetime.now

    def create_session_directory(self):
        self._base_directory.mkdir(parents=True, exist_ok=True)
        session_name = self._now().strftime('mdc_%Y%m%d_%H%M%S')
        session_directory = self._base_directory / session_name
        try:
            session_directory.mkdir()
        except FileExistsError as exc:
            raise RuntimeError(
                f'Waypoint session directory already exists: {session_directory}'
            ) from exc
        return session_directory


class RosbagWaypointDataCollector:
    """Collect a bounded message set for one waypoint into a rosbag2 bag."""

    def __init__(
        self,
        node,
        topic_specs,
        output_directory=None,
        storage_id='mcap',
        timeout_sec=10.0,
    ):
        self._node = node
        self._topic_specs = list(topic_specs)
        if output_directory is None:
            output_directory = Path.home() / 'mapping_data_collector_data'
        self._directory_manager = TimestampedWaypointDirectory(output_directory)
        self._session_directory = None
        self._storage_id = storage_id
        self._timeout_sec = float(timeout_sec)
        self._lock = Lock()
        self._complete = None
        self._writer = None
        self._remaining = {}
        self._active = False
        self._cached_messages = {}
        self._subscriptions = []
        self._create_subscriptions()

    @property
    def session_directory(self):
        return self._session_directory

    def begin_new_session(self):
        self._session_directory = self._directory_manager.create_session_directory()
        return self._session_directory

    def ensure_session(self):
        if self._session_directory is None:
            self.begin_new_session()
        return self._session_directory

    def reset_session(self):
        self._session_directory = None

    def collect_waypoint(self, waypoint_index):
        if rosbag2_py is None:
            raise RuntimeError('rosbag2_py is required to collect waypoint bags')

        bag_uri = self.ensure_session() / f'waypoint_{waypoint_index:04d}'

        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(uri=str(bag_uri), storage_id=self._storage_id),
            rosbag2_py.ConverterOptions(
                input_serialization_format='cdr',
                output_serialization_format='cdr',
            ),
        )

        for spec in self._topic_specs:
            writer.create_topic(
                rosbag2_py.TopicMetadata(
                    name=spec.name,
                    type=spec.type,
                    serialization_format='cdr',
                )
            )

        complete = Event()
        with self._lock:
            self._writer = writer
            self._remaining = {spec.name: spec.sample_count for spec in self._topic_specs}
            self._complete = complete
            self._active = True
            self._write_cached_messages_locked()

        missing = {}
        try:
            complete.wait(timeout=self._timeout_sec)
        finally:
            with self._lock:
                missing = dict(self._remaining)
                self._active = False
                self._complete = None
                self._remaining = {}
                self._writer = None

        if missing:
            self._node.get_logger().warning(
                f'Waypoint {waypoint_index} collection timed out; missing samples: {missing}'
            )
        return bag_uri

    def _create_subscriptions(self):
        for spec in self._topic_specs:
            msg_type = get_message(spec.type)
            self._subscriptions.append(
                self._node.create_subscription(
                    msg_type,
                    spec.name,
                    self._make_callback(spec.name),
                    self._qos_for_topic(spec.name),
                )
            )

    def _make_callback(self, topic_name):
        def callback(msg):
            with self._lock:
                if topic_name == '/tf_static':
                    self._cached_messages[topic_name] = msg
                if not self._active or topic_name not in self._remaining:
                    return
                self._write_message_locked(topic_name, msg)

        return callback

    def _write_cached_messages_locked(self):
        for topic_name, msg in self._cached_messages.items():
            if topic_name in self._remaining:
                self._write_message_locked(topic_name, msg)

    def _write_message_locked(self, topic_name, msg):
        self._writer.write(
            topic_name,
            serialize_message(msg),
            self._node.get_clock().now().nanoseconds,
        )
        self._remaining[topic_name] -= 1
        if self._remaining[topic_name] <= 0:
            del self._remaining[topic_name]
        if not self._remaining and self._complete is not None:
            self._complete.set()

    @staticmethod
    def _qos_for_topic(topic_name):
        if topic_name == '/tf_static':
            return QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        return 10
