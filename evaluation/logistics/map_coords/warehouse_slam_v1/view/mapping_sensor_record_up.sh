#!/usr/bin/env bash
# usage: ROS_DOMAIN_ID=<official run domain> mapping_sensor_record_up.sh [view_x view_y]
# Live viewer for the 1x mapping SENSOR RECORDING (no live map). Fixed frame odom, sim time,
# /tf,/tf_static -> /amr1/tf,/amr1/tf_static. Read-only (publishes nothing but RViz internals).
set -eo pipefail
: "${ROS_DOMAIN_ID:?set ROS_DOMAIN_ID to the official mapping run domain}"
D="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
exec rviz2 -d "$D/mapping_sensor_record.rviz" \
  -t "[매핑용 센서 기록 · 지도 없음] AMR odom + lidar (sim time, 1x) · domain ${ROS_DOMAIN_ID}" \
  --ros-args -p use_sim_time:=true -r /tf:=/amr1/tf -r /tf_static:=/amr1/tf_static -r __node:=mapping_sensor_record_view
