# 2025HUAT · FSD 无人驾驶系统（2025 赛季）

[![ROS 1 · Noetic](https://img.shields.io/badge/ROS_1-Noetic-22314E?style=flat-square&logo=ros)](CONTRIBUTING.md#development-setup)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?style=flat-square&logo=cplusplus)](src/control_core/CMakeLists.txt)
[![Python 3.8+](https://img.shields.io/badge/Python-3.8%2B-3776AB?style=flat-square&logo=python)](pyproject.toml)

面向大学生方程式无人车的 ROS 1 工作区，集成锥桶感知、定位、赛道规划、控制与车辆通信。

[模块分层](#模块分层) · [依赖与构建](#依赖与构建) · [任务与回放](#任务与回放) · [接口与配置](#接口与配置) · [开发与测试](#开发与测试)

## 模块分层

源码按八组 `*_core` / `*_ros` 组织：前者集中算法与协议，后者负责节点、消息转换、参数和话题接入；**这是职责边界，不代表所有 Core 都能脱离 ROS 独立构建或测试**。当前 Core 仍使用 catkin；`fsd_common` 依赖 `roscpp`、`diagnostic_msgs`，部分 Core 测试还要求 `rostest`。

| 模块前缀 | 当前实现与入口 |
|---|---|
| `perception` | 点云滤波、地面分割、聚类、锥桶评分与跟踪；ROS 层包含视觉融合及决策输入适配 |
| `vision` | 锥桶识别、颜色分类与回退处理；默认运行 Python ONNX 推理节点，也提供 C++ 实现 |
| `localization` | INS 状态估计、Mapper 与 GTSAM 因子图后端；默认主链为 Mapper |
| `planning` | 统一规划管线，整合直线、双圆拟合、Delaunay 赛道路径与速度规划；部分算法仍位于 ROS 包 |
| `control` | 直线、高速、八字及测试/EBS 控制器，输出统一车辆指令 |
| `simulation` | 车辆动力学、轮胎与锥桶传感器模型；不同于任务入口的 bag 回放开关 |
| `vehicle_interface` | 车辆协议处理、UDP 通信与 INS 消息桥接 |
| `vehicle_racing_num` | 比赛车号与任务指令处理 |

公共设施见 [`autodrive_msgs`](src/autodrive_msgs/)（消息与接口常量）、[`fsd_common`](src/fsd_common/)（共享类型与几何）、[`fsd_launch`](src/fsd_launch/)（任务编排）、[`fsd_visualization`](src/fsd_visualization/)（Marker 与 RViz）。[`ins`](src/ins/) 只保留历史 bag 使用的 `ASENSING.msg` 定义，不是独立 INS 驱动；实际桥接脚本位于 `vehicle_interface_ros`。

## 依赖与构建

环境目标为 **Ubuntu 20.04、ROS Noetic、C++17、Python ≥ 3.8、catkin_tools**。主要依赖：

| 用途 | 依赖与注意事项 |
|---|---|
| ROS 接入 | roscpp/rospy、消息生成、TF/TF2、cv_bridge、诊断与可视化消息等，见各包 `package.xml` |
| C++ 算法 | PCL、Eigen3、OpenCV、yaml-cpp、Boost；定位包通过 CMake **强制要求 GTSAM** |
| Python 视觉 | ONNX Runtime、OpenCV（`cv2`）、NumPy，以及 ROS Python 消息和 cv_bridge |
| 测试与报告 | GTest/rostest；性能工具的 Python 依赖见 [`perf_reports/requirements.txt`](perf_reports/requirements.txt) |

以下命令均在 **`2025/` 赛季工作区根目录**运行，先安装并配置 ROS、catkin_tools 与 rosdep：

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

`rosdep` 只能处理清单中声明且可解析的依赖，**不是全部依赖安装器**。例如 [`localization_core/CMakeLists.txt`](src/localization_core/CMakeLists.txt) 要求 GTSAM，但其 `package.xml` 未完整声明；需另行安装并让 CMake 能找到它。Python 推理运行时也需单独准备，C++ 视觉可选 ONNX 支持不等于默认 Python 节点无需 ONNX Runtime。

补齐依赖后，在 **`2025/` 工作区**构建并加载环境：

```bash
source /opt/ros/noetic/setup.bash
catkin build --no-status --summarize
source devel/setup.bash

# 只构建指定包及其工作区依赖
catkin build perception_ros
```

启动参数由 launch/YAML 配置。当前启动链未见自动读取 `.env` 的逻辑，复制 `.env.example` 不会使其中的路径、速率或后端选择自动生效。

## 任务与回放

四个赛项均有任务入口，位于 [`src/fsd_launch/launch/`](src/fsd_launch/launch/)；它们共享子系统编排，但默认参数并不完全相同。

| 赛项 | 入口文件 | 任务 |
|---|---|---|
| TrackDrive | [`trackdrive.launch`](src/fsd_launch/launch/trackdrive.launch) | 高速循迹 |
| Skidpad | [`skidpad.launch`](src/fsd_launch/launch/skidpad.launch) | 八字绕环 |
| Acceleration | [`acceleration.launch`](src/fsd_launch/launch/acceleration.launch) | 直线加速 |
| Autocross | [`autocross.launch`](src/fsd_launch/launch/autocross.launch) | 综合赛道 |

### 离线 bag 回放

任务入口的 `simulation:=true` 会启用 `/use_sim_time`、以 `--clock` 播放 rosbag，并跳过车辆通信子系统；**不会自动启动动力学闭环仿真**。

回放前准备点云 `/velodyne_points`、定位所需 INS 数据，以及默认视觉输入 `/resize_img_out`。回放工具包含 `/INS/ASENSING_INS` → `/sensors/ins` 桥接，但须核对 bag 的消息类型：当前桥接订阅 `autodrive_msgs/HUAT_Asensing`，不能仅凭同名话题认定兼容。

默认启用 Python 视觉且 `vision_require_model:=true`。需准备可加载的 ONNX 模型（默认 `src/vision_ros/models/yolo26l_48g/weights/best.onnx`）、推理依赖及图像流；模型缺失或初始化失败时视觉节点会报错退出，图像话题不同则用 `vision_image_topic` 显式指定。

以下示例在 **`2025/` 工作区**运行，先加载 ROS 与 `devel/setup.bash`，并将 bag 路径替换为实际数据：

```bash
roslaunch fsd_launch trackdrive.launch \
  simulation:=true bag:="$HOME/rosbag/track.bag" \
  rate:=0.3 start:=0 loop:=false rviz_mode:=main

# 无图像或无模型时，显式关闭视觉；此时不评估视觉/融合能力
roslaunch fsd_launch trackdrive.launch \
  simulation:=true bag:="$HOME/rosbag/track.bag" enable_vision:=false
```

### 实车接入

实车模式需要外部 LiDAR、相机、INS 驱动及正确的底盘网络/协议配置，并先核对车型参数与传感器标定。以下命令在 **`2025/` 工作区**、加载环境且硬件接入就绪后使用；它会接入车辆通信，不是离线演示：

```bash
roslaunch fsd_launch trackdrive.launch simulation:=false vehicle:=A13
```

[`scripts/vehicle/autoStartGkj/start.sh`](scripts/vehicle/autoStartGkj/start.sh) 是受限车端脚本：硬编码 `$HOME/2025huat`、依赖 GNOME Terminal，并引用外部 INS/相机驱动工作区，不能作为通用开箱启动命令。其 `command` 文件用于触发任务，使用前应逐项核对脚本及硬件条件。

### TrackDrive 常用参数

以下默认值来自 [`trackdrive.launch`](src/fsd_launch/launch/trackdrive.launch)，不应套用于所有任务或底层 launch：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `simulation` / `bag` | `false` / 空 | 切换 bag 回放；回放时必须提供 bag |
| `rate` / `start` / `loop` | `0.3` / `0` / `false` | 回放倍率、起始秒数、是否循环 |
| `launch_rviz` / `launch_viz` | `true` / `true` | RViz 与可视化节点分别开关 |
| `rviz_mode` | `main` | 支持 `main`、`global`、`pointcloud`、`dual` |
| `vehicle` / `control_mode` | `A13` / `4` | 车辆型谱与控制模式 |
| `backend` / `fg_shadow_mode` | `mapper` / `true` | 定位后端与因子图影子模式；切换后端需同时核对主链/回退配置 |
| `publish_dual_backends` | `false` | 是否发布双后端输出 |
| `enable_vision` / `vision_impl` | `true` / `py` | 默认启用 Python 视觉 |
| `vision_mode` / `vision_require_model` | `standard` / `true` | 视觉模式与模型强制加载 |
| `vision_image_topic` | `/resize_img_out` | 图像输入；模型路径用 `vision_model_path` 覆盖 |
| `decision_fusion_budget_sec` | `0.12` | 决策输入融合等待预算（秒） |
| `control_enable_pathlimits_v1_subscribe` | `true` | 控制默认消费 V1 |
| `control_enable_pathlimits_v2_subscribe` / `control_prefer_pathlimits_v2` | `false` / `false` | V2 订阅与优先级均需显式开启 |
| `control_enable_pathlimits_v2_auto_fallback` | `true` | V2 优先时允许回退 V1 |

V2 输入话题默认 `planning/pathlimits_v2`；`control_pathlimits_source_stale_timeout_sec=-1.0` 表示沿用控制的 `input_timeout_sec`。存在 V2 消息/发布实现不等于默认控制链已切换 V2。

## 接口与配置

默认主链由感知适配器将原始/融合锥桶整理到 `/perception/decision/detections`，供定位与规划使用；规划结合车辆状态产生路径约束，再由控制输出车辆指令。

| 默认话题 | 消息类型 / 用途 |
|---|---|
| `/velodyne_points` | `sensor_msgs/PointCloud2`，原始点云 |
| `/sensors/ins` | `autodrive_msgs/HUAT_InsP2`，定位输入 |
| `/perception/lidar_cluster/detections` | `autodrive_msgs/HUAT_ConeDetections`，原始锥桶 |
| `/perception/decision/detections` | `autodrive_msgs/HUAT_ConeDetections`，主链决策输入 |
| `/localization/car_state` | `autodrive_msgs/HUAT_CarState`，车辆状态 |
| `/planning/pathlimits` / `/planning/pathlimits_v2` | `autodrive_msgs/HUAT_PathLimits` / `HUAT_PathLimitsV2`，路径约束 |
| `/vehicle/cmd` | `autodrive_msgs/HUAT_VehicleCmd`，控制指令 |
| `/fsd/viz/*` | Marker/MarkerArray 可视化输出 |

`/Carstate`、`/vehcileCMDMsg` 是可选兼容链路，默认关闭。消息以 [`autodrive_msgs/msg/`](src/autodrive_msgs/msg/) 与 [`topic_contract.hpp`](src/autodrive_msgs/include/autodrive_msgs/topic_contract.hpp) 为准。

- **任务编排**：[`mission_stack.launch`](src/fsd_launch/launch/subsystems/mission_stack.launch) 串联感知、视觉、定位、规划、控制与工具；[`tools/`](src/fsd_launch/launch/tools/) 提供回放、RViz、话题桥接和调试入口。
- **车型与几何**：[`config/vehicles/A13/`](src/fsd_launch/config/vehicles/A13/) 与 [`vehicle_fleet.yaml`](src/fsd_launch/config/vehicle_fleet.yaml)；车型目录含本地覆盖示例，是否加载以对应 launch 的传参为准。
- **算法参数**：各 `*_ros/config/`，如 LiDAR 的 `lidar_base.yaml`/赛项配置、定位 `location.yaml`/`state_estimator.yaml`、规划 `high_speed_tracking.yml`、控制 `param.yaml`。覆盖顺序需结合包级 launch 核对。
- **接口、坐标与协议**：[`docs/system_specifications/`](docs/system_specifications/)、[`docs/integration/vcu_mapping.md`](docs/integration/vcu_mapping.md)；更换传感器或车型时不要直接沿用默认 TF 与标定。

## 开发与测试

算法改动优先落在对应 Core，ROS 接口改动同步更新 Wrapper、消息/配置与测试；测试分布在 Core 的 GTest、ROS 包的 rostest 及脚本工具的 pytest 中。规范见 [`CONTRIBUTING.md`](CONTRIBUTING.md) 与 [`代码质量指南`](docs/guides/code-quality-tools.md)。

以下命令在 **`2025/` 工作区**、构建并加载环境后使用；它们是开发入口，不表示本次已经执行或通过：

```bash
catkin run_tests --no-status --summarize
catkin_test_results build

# 定向测试
catkin run_tests perception_core
python3 -m pytest scripts/tools/tests

# 已启动任务时检查输入与输出
rostopic hz /velodyne_points
rostopic echo /perception/decision/detections
```

[`scripts/README.md`](scripts/README.md) 汇总实际工具：`ci/` 为契约检查，`validation/` 为回放验证，`benchmarks/` 为性能/A-B 工具，`tools/` 为数据分析。使用回放脚本前需检查其数据路径、任务参数及外部依赖；例如 `run_replay_reports.py` 的任务目录仍含固定数据路径，不宜直接套用。

性能报告工具依赖符合解析格式的日志，不会从任意 bag 自动推导性能结论。准备 [`perf_reports/requirements.txt`](perf_reports/requirements.txt) 中的依赖后，在 **`2025/` 工作区**对已有日志执行：

```bash
python3 perf_reports/scripts/perf_tool.py collect \
  --log-file "$HOME/.ros/log/latest/rosout.log" --scenario trackdrive --note "本次回放"
python3 perf_reports/scripts/perf_tool.py report
```

采集器识别 `[perf] node=... window=...` 及 `mean/p50/p95/p99/max` 统计字段；无匹配数据时不能用生成文件证明性能达标。详见 [`perf_reports/`](perf_reports/) 与其 [使用说明](perf_reports/README.md)，CLI 参数以实际脚本为准。

## 文档、来源与许可

- [技术文档中心](docs/README.md)：接口、感知/定位/规划设计与[赛事资料](docs/competition/)。
- [开发参考](CLAUDE.md)、[贡献指南](CONTRIBUTING.md)、[变更记录](CHANGELOG.md)：提供开发背景；与源码或 launch 冲突时以后者为准。
- [审计记录](docs/reports/remaining_work_audit_2026-03-06.md)与[交接记录](docs/reports/HANDOFF.md)：历史阶段资料，不是当前构建、测试或实车验证结论。
- 项目来源：[zhangjszs/ROS1-LTS-Final](https://github.com/zhangjszs/ROS1-LTS-Final)。高速规划源码保留 Oriol Gorriz / BCN eMotorsport 署名，见 [`DelaunayTri.hpp`](src/planning_ros/include/high_speed_tracking/modules/DelaunayTri.hpp) 等文件。

本赛季根目录 [`LICENSE`](LICENSE) 为 BSD-3-Clause，版权归 HUAT FSD Team。它不代表全部依赖、第三方代码、模型或数据统一授权：视觉包清单标注为 `BSD`，第三方实现还保留各自署名；使用和分发前应分别核对相应组件的原始许可及模型/数据授权，保留版权声明。

维护者：**kerwin** · [zhangjszs@foxmail.com](mailto:zhangjszs@foxmail.com)
