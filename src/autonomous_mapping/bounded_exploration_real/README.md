# Bounded autonomous exploration: Yumi

Port từ `zackon_build_up` (branch `feature/automatic-map-exploration`, commit `0470d7c`) sang Yumi. Gồm hai package:

- `frontier_exploration_ros2`: frontier explorer (C++), giữ nguyên.
- `bounded_exploration_real`: mission giới hạn vùng chữ nhật, đã chỉnh cho Yumi.

## Khác với bản Zackon

| Mục | Zackon | Yumi |
| --- | --- | --- |
| Package phần cứng | `view_robot_pkg` | `yumi_robot_pkg` (`MAP_GENERATING.launch.py`) |
| Nav2 gốc | `nav2_params.yaml` (MPPI) | `nav2_gostraight.yaml` (RegulatedPurePursuit), đổi bằng `nav2_params_file:=` |
| Footprint | 0,60 x 0,50 m | 1,04 x 0,88 m đọc từ `yumi_geometry.yaml`, ghi đè cả hai costmap; inflation >= 0,73 m |
| Margin ROI | >= 0,391 m | >= 0,681 m (bán kính ngoại tiếp), mặc định 0,80 m |
| Velocity arbiter | MAP_GENERATING tự chạy | `real.launch.py` tự include `velocity_arbiter.launch.py` khi `start_hardware:=true` |
| `mapping_hold` | có sẵn trong arbiter | đã thêm vào `yumi_robot_pkg/velocity_arbiter.py` |
| Camera depth | tùy chọn | chưa hỗ trợ (`use_camera:=true` báo lỗi) |

Luồng lệnh vận tốc: controller/behavior → `/cmd_vel_nav` → velocity_smoother → `/cmd_vel_smoothed` → collision_monitor → `/cmd_vel_sources/navigation` → velocity_arbiter → `/cmd_vel`.

Session config Nav2 được ghi ra `/tmp/bounded_exploration_yumi_nav2_*.yaml`; file trong `yumi_robot_pkg` không bị sửa. Keepout tĩnh và speed filter của Yumi được thay bằng keepout động `/bounded_exploration/filter_info`.

## Chạy

Không chạy cùng lúc với `NAV2_BRINGUP` / AMCL / map_server / Nav2 khác: SLAM và AMCL sẽ tranh TF `map → odom`, và hai Nav2 tranh action `/navigate_to_pose`.

```bash
cd ~/yumi_phat_bang
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select frontier_exploration_ros2 bounded_exploration_real
source install/setup.bash
ros2 launch bounded_exploration_real real.launch.py half_length_m:=3.0 half_width_m:=3.0
```

Launch không tự gọi `start`. Khi driver, LiDAR, SLAM và Nav2 đã lên, kiểm tra RViz, vùng trống trước robot, E-stop vật lý và tay điều khiển PS2, rồi:

```bash
ros2 service call /bounded_exploration/start std_srvs/srv/Trigger '{}'
ros2 service call /bounded_exploration/get_status std_srvs/srv/Trigger '{}'
ros2 service call /bounded_exploration/cancel std_srvs/srv/Trigger '{}'
```

`state=arming` nghĩa là còn chờ điều kiện; xem `detail`. Map lưu vào `~/yumi_maps/bounded_exploration`.

Nếu phần cứng đã chạy riêng: `start_hardware:=false start_slam:=false`, và velocity_arbiter đang chạy phải là bản có `mapping_hold` (khởi động lại sau khi build).
