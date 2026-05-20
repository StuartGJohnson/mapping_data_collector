# mapping_data_collector

ROS 2 `ament_python` package for collecting per-waypoint datasets from RViz-selected
map positions. As this node uses nav2 to navigate through the waypoints, it stops and collects desired sensor data before moving on to the next waypoint. The intention is to remove the vagaries of continuous motion SLAM (e.g., slam_toolbox) from the map building process, and to eliminate motion blur issues. The collected data is collected into rosbag2 bags for later use in map building.

## Runtime Model

- Subscribe to `/clicked_point` and queue each `geometry_msgs/msg/PointStamped`.
- Expose `/execute_waypoints` as a `nav2_msgs/action/FollowWaypoints` action server.
- Navigate to each queued point using Nav2's `/navigate_to_pose` action server.
- Once motionless at a waypoint, record the configured topic samples into one rosbag2
  bag directory per waypoint.

The action goal may also provide `FollowWaypoints.Goal.poses`; when poses are supplied
in the goal, they are executed instead of the clicked-point queue.

## Execute Queued Waypoints

After selecting points with RViz's Publish Point tool, execute the current internal
queue with an empty `poses` goal:

```bash
ros2 action send_goal /execute_waypoints nav2_msgs/action/FollowWaypoints "{poses: []}"
```

The node clears the execution queue when it accepts queued points for execution. The
RViz marker display is retained.

Successive calls to `/execute_waypoints` append more `waypoint_NNNN` bag directories
to the active `mdc_YYYYMMDD_HHMMSS` session. Waypoint numbering continues from the
previous execution.

To explicitly start a new dataset, reset the waypoint state:

```bash
ros2 action send_goal /reset_waypoints nav2_msgs/action/Wait "{time: {sec: 0, nanosec: 0}}"
```

This clears the current clicked-point queue, clears the RViz waypoint markers, resets
the waypoint counter to `waypoint_0000`, and causes the next `/execute_waypoints` call
to create a new timestamped `mdc_YYYYMMDD_HHMMSS` directory.

## Launch

```bash
ros2 launch mapping_data_collector mapping_data_collector.launch.py
```

The standard launch file records `/tf`, `/tf_static`, `/scan`, and `/odom`. Override
the number of scan messages stored per waypoint with:

```bash
ros2 launch mapping_data_collector mapping_data_collector.launch.py scan_sample_count:=10
```

Waypoint bags are written under `$HOME/mapping_data_collector_data` by default using
the rosbag2 MCAP storage backend. The first execution after node startup or
`/reset_waypoints` creates a timestamped session directory using the form
`mdc_YYYYMMDD_HHMMSS`, and each waypoint bag is written below that session directory:

```text
$HOME/mapping_data_collector_data/
  mdc_20260520_143005/
    waypoint_0000/
      waypoint_0000_0.mcap
      metadata.yaml
    waypoint_0001/
      waypoint_0001_0.mcap
      metadata.yaml
```

Queued points are published as persistent RViz markers on
`/mapping_data_collector/waypoint_markers`. The execution queue is cleared when queued
waypoints are executed, but the marker display is intentionally retained.

To launch RViz with the package display config:

```bash
ros2 launch mapping_data_collector mapping_data_collector.launch.py start_rviz:=true
```

To force a different rosbag2 storage plugin:

```bash
ros2 launch mapping_data_collector mapping_data_collector.launch.py bag_storage_id:=sqlite3
```

## In action

![mapping_data_collector in action](mdc_in_action.png)
