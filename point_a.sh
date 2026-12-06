#!/usr/bin/env bash
ros2 topic pub --once -w 1 /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: 0.014, y: 3.443, z: 0.0}, orientation: {w: 1.0}}}"