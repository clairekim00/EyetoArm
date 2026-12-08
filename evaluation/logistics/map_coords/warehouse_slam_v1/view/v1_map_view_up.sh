#!/usr/bin/env bash
# usage: v1_map_view_up.sh servers   -> map_server(/map) + keepout map_server(/keepout_mask) + static TF, domain 89 LOCALHOST
#        v1_map_view_up.sh rviz <cfg> -> RViz (validation view only, NOT the operating map)
set -eo pipefail
export ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
E=/home/user/EyetoArm/evaluation/logistics/map_coords/warehouse_slam_v1
source /opt/ros/jazzy/setup.bash
case "$1" in
 servers)
  ros2 run nav2_map_server map_server --ros-args -r __node:=v1_eval_map_server -p yaml_filename:=$E/map/sort_warehouse_racks_v1.yaml -p frame_id:=map -p topic_name:=map &
  ros2 run nav2_map_server map_server --ros-args -r __node:=v1_keepout_map_server -p yaml_filename:=$E/keepout/sort_warehouse_racks_v1_keepout.yaml -p frame_id:=map -p topic_name:=keepout_mask &
  ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id v1_view_anchor --ros-args -r __node:=v1_view_static_tf &
  sleep 3; ros2 run nav2_util lifecycle_bringup v1_eval_map_server v1_keepout_map_server; wait ;;
 rviz)
  exec rviz2 -d "$2" -t "[검증용 화면 · 운영 지도 아님] 평가 지도 sort_warehouse_racks_v1 (0.025 m, combined QA PASS) + keepout 후보 · domain 89" ;;
esac
