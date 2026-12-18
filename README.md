# Swarm_Turtles_Master 集中式二维定位

五台小车只采集本机 MicoVIO、UWB、RTK。Master 在每个源域各订阅一个同名话题，统一记录、解算和显示。所有设备连入同一 Wi-Fi，允许设备互访和 DDS 发现。Master 无需连接车载串口。

## 构建和运行

使用 ROS 2 Humble、colcon、Eigen3、SQLite3 开发库、Qt5 Widgets。这里与 Swarm_Turtles 有同名包，建议在全新终端分别加载各工作区。

```bash
cd ~/Swarm_Turtles_Master
source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
export ROS_LOCALHOST_ONLY=0
ros2 launch swarm_robot_bringup master_launch.py
```

无桌面环境可追加 `gui:=false`。可覆盖 `config:=/绝对路径/fleet.yaml`、`master_domain:=30` 和 `db_path:=/绝对路径/新的.db`。
结束采集请对总启动按 Ctrl+C，关闭窗口只退出显示。每次启动使用新库，遇到已存在的路径会拒绝追加。
需要单独打开前端时，在另一个已加载 Master 的终端中执行以下命令。

```bash
ROS_DOMAIN_ID=30 ros2 run robot_front_end live_global_trajectory_node --ros-args \
  --params-file src/applications/swarm_robot_bringup/config/fleet.yaml
```

## 域和设备

[统一配置](src/applications/swarm_robot_bringup/config/fleet.yaml) 通过两个等长数组按下标关联。当前临时使用以下值，参考车为 UWB 1。使用软链接安装后，修改 YAML 并重启即可。

| UWB ID | 1 | 2 | 3 | 4 | 5 |
| --- | --- | --- | --- | --- | --- |
| ROS_DOMAIN_ID | 41 | 42 | 43 | 44 | 45 |

沿用原项目前端的源域校验范围 0–232，源域应唯一并避开 Master 域。硬件 UWB ID 也应唯一。每个接收节点用独立 DDS 上下文加入源域，数据库保存实际接收域。若包内 domain_id 或 id 不符合配置，记录器报错并拒收，避免跨车混记。各端的 [robot_interfaces](src/interfaces/robot_interfaces/msg/TurtleObservation.msg) 需保持一致。

## 数据路径

1. [data_logger](src/applications/data_logger/src/continuous_logger_node.cpp) 从每个源域接收 `/turtle/observation`，每 40 ms 提交一次 SQLite WAL 事务。主库位于工作目录的 `log/master/<启动时间>/logger.db`。
2. [relative_localization](src/algorithms/relative_localization/src/initial_relative_pose_solver_node.cpp) 只读打开同一个库，每 50 ms 按 seq 增量读取已提交的完整观测。采用 Swarm_Drones 的二维配准、UWB 时间对齐和相对位姿跟踪。仅使用 MicoVIO 局部 XY、朝向和 UWB 测距。RTK 仅用于记录和评估。
3. [robot_front_end](src/applications/robot_front_end/src/live_global_trajectory_node.cpp) 在 Master 域接收来自数据库的观测和两个解算话题。显示参考车里程计坐标系中的轨迹、各车在线及 RTK 状态、车体相对位姿、测距与解算距离之差。拖动平移，滚轮缩放，点击「适应视图」恢复自动缩放。

| Master 话题 | 含义 |
| --- | --- |
| /master/observation | 最近写入的车端原始观测，按 domain_id 和 id 区分 |
| /initial_relative_transforms | 从各车局部里程计系到参考车里程计系的固定二维变换 |
| /current_relative_poses | 对端车体在参考车当前车体系中的相对位姿，带 UWB 时间和 VALID、WAITING 或 STALE 状态 |

默认使用 huber_tree_v2，也支持 basic_ls_v1、two_stage_gnc_v1、huber_bias_v3。UWB 时间以 uint32 毫秒计，可回绕。检测到大幅倒退时清除旧解。默认对齐时留出 250 ms，最大里程计插值间隔 200 ms。
首轮尝试需要参考车与至少一个对端有 5 秒已对齐测距，每条待解边至少 20 个样本，此后每 2 秒尝试重新估计固定变换，历史窗口为 120 秒。相对位姿按 20 Hz 更新，里程计超过 1 秒未更新时标为过期。

单车可检查数据入库和参考车轨迹。多车应在同一个 UWB 同步网络，测距图要连通，各车要有充分且不同的平面运动。长时间静止或同速直线行驶可能无法确定坐标变换。各天线高度应尽量一致，二维算法直接使用 UWB 距离，未做高度差或天线杆臂补偿。暂未加入底盘控制与编队下发。

## 检查记录

`observations` 每行一个包，包含域、UWB ID、system_time、Master 接收单调时刻、里程计位姿、传感器年龄、RTK 状态和坐标。packet_cdr 为完整 TurtleObservation，保留速度、协方差等。以 seq 关联 `ranges` 的目标 ID、距离和两种 RSSI。缺失的浮点数按 SQL NULL 记录。真值筛选用 rtk_fixed=1，航向另查 heading 是否为空。

```sql
SELECT domain_id, robot_id, COUNT(*) AS packets, SUM(has_odom) AS odom,
       SUM(has_rtk) AS gps_frames, SUM(rtk_fixed) AS fixed
FROM observations GROUP BY domain_id, robot_id;

SELECT o.domain_id, o.robot_id, o.system_time, r.target_id, r.distance_m
FROM observations o JOIN ranges r USING(seq) ORDER BY seq DESC LIMIT 20;
```

记录中请使用 SQLite 在线备份。正常 Ctrl+C 退出时记录器会提交最后一批并执行 WAL 检查点。若进程被强制终止或日志提示数据库忙，保留配套 WAL 文件再用 SQLite 备份，避免缺失最新数据。

## 本地五域测试

构建并加载本工作区后运行 `python3 scripts/test_fleet.py`。测试使用本机域 80–85、临时数据库和离屏 Qt，不依赖车载硬件。
覆盖错域包拒收、五车各 200 包、4,000 条测距、时钟回绕、相对 XY 和航向、断流过期及退出后单文件归档。
测试故意发送一个错误包，日志中的相应 Rejected packet 属于预期。示例截图使用无噪声模拟数据，RTK 固定解标志由测试生成。

![五车模拟轨迹与实时相对位姿](docs/five_turtles_sim.png)
