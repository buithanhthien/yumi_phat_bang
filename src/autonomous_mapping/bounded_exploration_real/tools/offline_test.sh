#!/usr/bin/env bash
# Offline smoke test in an isolated ROS domain; never touches the real robot.
# Usage: bash offline_test.sh <log_dir>
trap "" INT TERM
L=${1:-/tmp/bounded_exploration_offline}; mkdir -p "$L"
cd "$(dirname "$0")/../../../.." || exit 1
source setup_yumi.bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
T=src/autonomous_mapping/bounded_exploration_real/tools
python3 - "$L/rsp.yaml" <<'PY'
import sys, yaml
urdf = open('src/yumi_robot_pkg/urdf/robot_description.urdf').read()
yaml.safe_dump({'robot_state_publisher': {'ros__parameters': {'robot_description': urdf}}}, open(sys.argv[1], 'w'))
PY
python3 $T/fake_world.py > "$L/fake.log" 2>&1 &
ros2 run robot_state_publisher robot_state_publisher --ros-args --params-file "$L/rsp.yaml" > "$L/rsp.log" 2>&1 &
ros2 run yumi_robot_pkg velocity_arbiter --ros-args --params-file src/yumi_robot_pkg/config/twist_mux.yaml > "$L/arb.log" 2>&1 &
ros2 topic echo /cmd_vel geometry_msgs/msg/Twist > "$L/cmd_vel.log" 2>&1 &
ros2 launch bounded_exploration_real real.launch.py start_hardware:=false start_slam:=false rviz:=false auto_save:=false half_length_m:=2.5 half_width_m:=2.0 > "$L/launch.log" 2>&1 &
sleep 25
for n in controller_server planner_server behavior_server velocity_smoother collision_monitor bt_navigator; do printf "%s: " $n; ros2 lifecycle get /$n 2>&1; done
ros2 param get /planner_server GridBased.allow_unknown; ros2 param get /planner_server GridBased.tolerance
echo "== START"; ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}' | tail -1
sleep 30
ros2 service call /bounded_exploration/get_status std_srvs/srv/Trigger '{}' | tail -1
echo "== goal history markers"; timeout 4 ros2 topic echo --once /bounded_exploration/goal_history 2>/dev/null | grep -c "ns: goal_label"
ros2 service call /bounded_exploration/cancel std_srvs/srv/Trigger '{}' > /dev/null; sleep 4
kill -INT 0; sleep 5; kill -TERM 0; sleep 2
echo "== goals"; grep -E "Goal #" "$L/launch.log" | sed -E 's/.*\]: //' | head -12
echo "== states"; grep -E "mission-.*state" "$L/launch.log" | sed -E 's/.*"state": "([a-z_]+)", "detail": "([^"]*)".*/\1 | \2/' | uniq
echo "== errors"; grep -i -E "error|exception|fatal" "$L/launch.log" | grep -v -i -E "ExternalShutdown|Inflation layer|ROS adapter" | head -10
echo "== DONE"
