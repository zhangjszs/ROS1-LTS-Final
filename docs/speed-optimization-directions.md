# 运行时速度优化方向

> 面向本仓库 ROS 1 Noetic 方程式无人驾驶栈。结论来自当前源码、launch、配置与仓库内已有测量记录。
>
> 本文只给出可落地的改动点、预期收益、改动成本和风险。文中数字均标注出处；没有仓库记录的收益一律写成待测，不编造基准。

## 1. 范围与读法

主链路（`trackdrive` 默认）大致是：

```
/velodyne_points
  → lidar_cluster（nodelet，event_driven）
  → /perception/lidar_cluster/detections          （raw）
  → 视觉融合（可选）→ /perception/fusion/detections
  → cone_detection_adapter（holdoff 等待）
  → /perception/decision/detections
  → localization → /localization/cone_map + /localization/car_state
  → planning_pipeline（high_speed）→ /planning/pathlimits
  → control_node（硬编码 10 Hz）→ /vehicle/cmd
  → vehicle_interface（回调内 UDP 下发）
```

视觉默认开启（`enable_vision:=true`，`vision_impl:=py`），与 LiDAR 并行；融合命中与否由 `cone_detection_adapter` 的 holdoff 决定主链路何时把锥桶交给定位。

每条方向都区分：

- **已实现**：当前默认路径已经在跑的优化，后续工作应建立在其上。
- **待做**：代码或配置里尚未接通、或只做了一半的改动。

优先级按「收益 / 改动成本」排序，同时避开未授权的安全面大改。控制频率、转向速率、EBS 相关路径属于安全关键面，实施前需要明确授权和回放/实车验收。

## 2. 仓库内可用的测量记录

只引用仓库里已经写下的数字。不同记录来自不同日期、机器和代码版本，不能直接横比成“当前实车延迟”。

| 记录 | 出处 | 数字 | 使用时注意 |
| --- | --- | --- | --- |
| LiDAR 聚类分阶段耗时 | `perf_reports/reports/perf_report_92f879fc_20260116_172331.md`（同内容亦见 `..._162202.md`） | `t_pass_ms` 均值 2.375 ms；`t_ground_ms` 均值 27.711 ms；`t_cluster_ms` 均值 4.691 ms；`t_total_ms` 均值 34.906 ms，P95 38.014 ms；平均输入点数 32102；发布 `bytes` 均值 251127.627 | 2026-01-16，commit `92f879fc`，WSL2。地面分割约占当时总时间 79.39%。之后默认地面方法已切到 FGS，这组数字不能代表当前 FGS 路径。 |
| 高速规划耗时 | 同上 | `t_delaunay_ms` 均值 0.295 ms；`t_way_ms` 均值 3.493 ms；`t_total_ms` 均值 4.645 ms，P95 10.512 ms | 规划耗时明显低于同期 LiDAR 聚类。 |
| ROI `x_max` 50→70 后的感知延迟 | `docs/modules/perception/lidar_pipeline_analysis.md` Experiment Task #3（2026-04-25） | Total latency p50：12.51 ms → 15.46 ms；p95：34.04 ms → 31.51 ms | 这是该次 A/B 的感知延迟，范围止于感知输出。 |
| 视觉推理与积压 | `docs/plans/2026-03-09-vision-latency-fastpath-design.md` | `inference_stage_ms` 稳定在约 470–480 ms；当时的主导项是 `inference_stage_ms` | 设计文档中的回放观察；`perf_reports/` 中没有对应正式报告。 |
| 视觉发布滞后基线 | `scripts/tools/run_replay_reports.py` | `baseline_lag`：trackdrive 470 ms，skidpad 682 ms；`baseline_infer`：trackdrive 429 ms，skidpad 442 ms | 脚本内对照基线，用来比较回放报告；本次未重新跑该脚本。 |
| 视觉积压成因 | `docs/plans/2026-03-08-vision-backlog-fix-design.md` | 视觉输出大约 2 Hz；检测发布时间可比 header 晚数秒 | 描述的是 latest-frame worker 落地前的积压问题。 |
| 融合等待预算 | `docs/plans/2026-03-08-legacy-budget-default-015-design.md`；各 mission launch | 旧默认 0.20 s 改为 0.15 s；`trackdrive` / `autocross` 现默认 `decision_fusion_budget_sec=0.12`，`acceleration` 0.10，`skidpad` 0.15 | 预算是等待上限，与测得的融合耗时分开记录。 |
| 控制端到端告警阈值 | `src/control_ros/src/control_node.cpp` | 实车 `kE2eLatencyWarnSec = 0.1`（100 ms）；仿真告警阈值 0.5 s | 这是告警阈值。仓库里没有一份当前主链路的 `e2e_latency_mean_ms` 汇总报告。 |
| 点云内存池“预期效果”表 | `src/perception_ros/docs/point_cloud_pool_integration.md` | 文中写了 25 ms→23 ms 等对比 | **不能当作测量结果。** 同页写的是“预期效果”，且流水线并未调用内存池（见第 3.2 节与第 9.1 节）。 |
| 内存池单测耗时 | `src/perception_core/test/test_point_cloud_pool.cpp` | 测试只打印对比，不断言加速比，也不写入 `perf_reports/` | 不能引用为流水线收益。 |

`trackdrive.launch` 把回放速率默认设为 `0.3`，注释写明“降低速率让 processing 跟得上”。这说明完整任务回放在默认负载下仍可能跟不上实时；该注释本身只说明回放策略，分阶段耗时仍以第 2 节表格为准。

## 3. 已核实的现状（含任务里点名的已知项）

### 3.1 已实现、应保留

1. **LiDAR 聚类以 nodelet 运行。**  
   `src/perception_ros/launch/lidar_cluster.launch` 启动 `lidar_cluster_nodelet_manager`，并 `load nodelet_lidar/Lidar_Cluster_Nodelet`。`src/fsd_launch/launch/subsystems/perception.launch` 包含该 launch。  
   同一 manager **只加载这一个 nodelet**。`cone_detection_adapter_node` 是独立 node。因此 nodelet 的进程内零拷贝目前基本用不上：点云仍从驱动/rosbag 经 TCPROS 进入该进程，检测结果再经 TCPROS 离开。

2. **默认 `pipeline_mode` 为 `event_driven`。**  
   `src/perception_ros/config/lidar_base.yaml`：`pipeline_mode: event_driven`，`legacy_poll_hz: 10.0`。  
   `src/perception_ros/src/nodelets/lidar_cluster_nodelet.cc` 在 event_driven 下不启动 poll 线程；`pointCallback` 里直接 `runOnceLocked()`。独立节点 `lidar_cluster_node.cpp` 在该模式下走 `ros::spin()`。`legacy_poll` 仍保留，用于对照。

3. **距离自适应体素降采样默认开启。**  
   `lidar_base.yaml`：`filters/distance_adaptive_voxel/enable: true`，`near_leaf: 0.08`，`far_leaf: 0.03`，`dist_threshold: 10.0`。  
   实现位于 `src/perception_core/src/utility.cpp` 的 `DistanceAdaptiveVoxelFilter`：近处大体素、远处小体素，用来保住远距稀疏锥桶。地面分割在降采样之前执行（`lidar_cluster_core.cpp` 注释：避免体素质心污染 `min_z`）。

4. **视觉 Python 节点只保留最新帧，并在有更新帧时跳过重推理。**  
   `src/vision_ros/scripts/vision_node_py.py`：图像订阅 `queue_size=1`；`LatestFrameBuffer` 覆盖旧帧；`~node/skip_heavy_if_newer_pending` 默认 `True`。若推理开始前已有更新帧且 fallback 可用，则跳过 `_detect_onnx()`。设计说明见 `docs/plans/2026-03-09-vision-latency-fastpath-design.md`。  
   ONNX Runtime：有 CUDA 则优先 `CUDAExecutionProvider`；`ORT_ENABLE_ALL`；`intra_op_num_threads` 默认 2（`vision_base.yaml` 的 `inference/num_threads: 2`）。输入默认 1152×1152。  
   `trackdrive.launch` 默认 `vision_impl: py`。C++ 路径存在（`vision_impl:=cpp` → `vision_node`），实现细节见第 7.3 节。

5. **其它已经落地、和速度直接相关的点：**
   - ROI 使用 `CropBox` 单次遍历（`filters/use_cropbox: true`）。
   - 地面分割默认 `ground_method: fgs`；`lidar_base.yaml` 仍留有 `force_fgs_fast_path: true`，但 `lidar_cluster_ros.cpp` 并不读取该键。
   - 聚类默认 `euclidean` + FEC（`cluster/fec/enable: true`，`quality: 0.3`）。
   - SOR 默认关闭（代码默认 `filters_.sor.enable = false`，`lidar_base.yaml` 未打开）。
   - 多帧累积默认关闭（`cluster/multi_frame/enable: false`）。
   - `pointCallback` 用 `pcl::fromROSMsg` 填入新点云后，`SetInputCloud(std::move(cloud))` 把所有权交给 core，避免再做一次 PCL 深拷贝。
   - 发布侧复用 `pub_pc_msg_` / `pub_cones_msg_`。
   - 调试 marker 在无订阅者时跳过（`debug_marker_pub_.getNumSubscribers()`）。
   - 高速规划在回调里同步 `cone_map` 与 `car_state` 后立即计算，不靠 `SpinOnce` 做规划。
   - 定位 `coneCallback` 在回调内完成地图更新。
   - 车辆接口在命令回调里立刻 UDP 下发，不额外等 100 Hz 循环。

### 3.2 文档或参数看起来已优化、实际未接通

**`PointCloudPool` 未进入流水线。**

- 实现与单测：`src/perception_core/include/perception_core/point_cloud_pool.hpp`、`src/perception_core/src/point_cloud_pool.cpp`、`src/perception_core/test/test_point_cloud_pool.cpp`。
- 说明文档：`src/perception_core/docs/point_cloud_pool_usage.md`、`src/perception_ros/docs/point_cloud_pool_integration.md`。后者写“已集成到 perception_ros，可通过配置启用”，并指向不存在于当前默认 launch 路径中的用法。
- `lidar_base.yaml` 有 `use_point_cloud_pool: false`。
- `lidar_cluster_ros.cpp` **只读取该参数并在 true 时打日志**。全仓库 C++ 中，`use_point_cloud_pool_` 没有第二次使用；`GlobalPointCloudPool` 只出现在池实现和单测。
- 流水线仍到处 `new pcl::PointCloud<PointType>`，例如 `utility.cpp` 的 near/far 临时云、地面分割输出、聚类分段云。`lidar_cluster::init()` 会预分配 `g_not_ground_pc` 等成员，属于独立的成员复用路径，与 `PointCloudPool` 无关。

因此后文把内存池列为**待做**，不把它算作已生效优化。

### 3.3 当前仍明显拖慢主链路的事实

1. **控制环硬编码 10 Hz。** `src/control_ros/src/control_node.cpp` 末尾 `ros::Rate rate(10)`，launch 与 `param.yaml` 都没有控制频率参数。规划路径即使 20 Hz 或按锥桶帧到达，控制仍最多约 100 ms 才取一次最新状态。
2. **视觉推理约 470–480 ms**（见第 2 节）。`trackdrive` 融合预算只有 0.12 s，视觉结果经常赶不上 holdoff，adapter 以 `no_fused` / `late_fused` 回退 raw。
3. **融合订阅话题与视觉发布话题不一致。**  
   - 视觉 Python / C++ 发布 `/perception/vision/detections`（`topic_contract.hpp` 的 `kVisionDetections`）。  
   - `lidar_base.yaml` 写的是 `fusion/topics/vision_detections: "/vision/detections"`。  
   - `lidar_cluster_ros.cpp` 在存在 `fusion/enabled` 时读取该 yaml 键，因此默认会订阅 `/vision/detections`。  
   - 车辆 overlay `A13/perception.yaml` 没有改这个话题。  
   若运行时没有 local overlay 纠正，融合收不到视觉，adapter 每帧等到 holdoff 结束才发 raw。这是配置级延迟，应先用 `rostopic info /perception/lidar_cluster/lidar_cluster_node/...` 或 adapter trace 的 `reason=no_fused` 核实。
4. **检测消息携带整簇点云。** `HUAT_ConeDetections` 含 `pc[]` 与 `pc_whole`。`publishOutput` 为每个锥桶 `toROSMsg` 一次，再把整锥云放进 `pc_whole`。2026-01 报告里 lidar_cluster 发布 `bytes` 均值约 251 KB/帧。定位 `ToCore` 只用坐标、置信度、包围盒，不用这些点云。
5. **中间点云无条件发布。** `passthrough` / `no_ground` / `cones` 每帧都 `toROSMsg` 并 publish，没有像 debug marker 那样检查订阅者。
6. **C++ 视觉路径缺少 Python 已有的延迟策略。** `vision_node.cpp` 在 `imageCallback` 里同步跑完整推理；没有 latest-frame worker，也没有 `skip_heavy_if_newer_pending`。`onnx_backend.cpp` 只建 CPU session，不挂 CUDA EP；`use_fp16` 被读入配置但 `initialize()` 未使用。`createBackend()` 只接受 `"onnx"`，没有 TensorRT 后端。
7. **若干节点仍是 `spinOnce` + 固定频率：** 定位 50 Hz、规划 pipeline 默认 20 Hz、直线/八字规划默认 10 Hz、车辆接口 100 Hz 循环（命令本身走回调）。event_driven 只覆盖了 LiDAR 聚类。

## 4. 优先级总表

按收益相对改动成本排序。同一优先级内，先做验证成本低、不碰安全面的项。

| 优先级 | 方向 | 状态 | 预期收益 | 改动成本 | 主要风险 |
| --- | --- | --- | --- | --- | --- |
| P0 | 核对并修正融合视觉话题，使 `/perception/vision/detections` 真正进入 fusion | 待做（配置/契约） | 若当前确实订错话题，可去掉每帧最多 `decision_fusion_budget_sec` 的空等（trackdrive 默认 0.12 s） | 低 | 话题改对后融合开始真正工作，颜色语义和 adapter 统计会变，需跑颜色回归 |
| P0 | 主链路检测消息瘦身：定位/规划不需要的 `pc[]`/`pc_whole` 改为可选；中间点云按订阅者发布 | 待做 | 降低序列化、拷贝和跨进程带宽；2026-01 记录约 251 KB/帧量级的发布负载可下降 | 中 | 可视化、`pcd` 工具、旧 bag 回放若依赖簇点云会断 |
| P0 | 控制频率参数化，并从 10 Hz 提到与规划/定位匹配的频率（建议先 20–50 Hz 回放） | 待做；安全关键 | 去掉最多约 100 ms 的控制取样等待 | 中 | 转向速率限制按控制周期施加，尚未按秒换算；油门积分按 tick 累加；必须重标定并做安全验收 |
| P1 | 视觉推理加速：默认评估 `vision_impl:=cpp` 或给 Python 降输入尺寸；C++ 补 CUDA / latest-frame；再考虑 TensorRT / FP16 / INT8 | 部分已实现（Python CUDA、skip、queue=1）；加速本身待做 | 针对仓库记录的 470–480 ms 推理；提高 0.12 s 预算内的融合命中 | 中到高 | 精度下降、CUDA/TensorRT 环境差异、C++ 路径当前会阻塞回调 |
| P1 | 调度：控制改为“新 PathLimits 或定时”混合触发；直线/八字规划改为事件驱动；C++ 视觉移出回调 | 待做 | 减少固定周期空转和最多一个周期的排队 | 中 | 看门狗、仿真时间、`spinOnce` 与 timer 交互 |
| P1 | 小消息打开 `tcpNoDelay`；收紧控制/规划队列；图像订阅补 `buff_size` | 待做 | 降低小消息在 TCP 上的额外等待；避免控制队列堆积旧路径 | 低 | `tcpNoDelay` 增加小包数量；队列过小会丢突发帧 |
| P1 | 实车关闭 RViz / 按需关闭 `launch_viz`；关掉定位 debug topics 与 A13 畸变 debug 发布 | 待做（launch/配置） | 少一批序列化和可视化回调；`trackdrive` 默认 `launch_rviz` 与 `launch_viz` 均为 true | 低 | 只影响观测，不影响算法；比赛脚本要同步 |
| P2 | 把 adapter、可视化或未来的驱动侧 nodelet 装进同一 manager，做进程内指针传递 | 待做；当前 manager 只有一个 nodelet | 去掉 adapter 这一跳的 TCPROS 序列化 | 中到高 | nodelet 崩溃域合并；消息类型仍要能独立运行 |
| P2 | 真正接通 `PointCloudPool`，并复用 `DistanceAdaptiveVoxelFilter` 的临时云 | 待做；池已实现但未使用 | 降低每帧多次堆分配；收益需在接通后用 `perf_stats` 实测 | 中 | 池对象生命周期与 PCL `Ptr` 别名；文档中的预期百分比不能当验收标准 |
| P2 | 感知算法侧：保持 FGS / CropBox / FEC / 自适应体素；仅在 `perf_stats` 证明热点后微调 leaf、FEC quality、是否重开 SOR | 大部分已实现 | 2026-01 旧路径里地面分割占 79%，当前应以 FGS 的新测量为准 | 低到中 | 降采样过狠会伤 30–70 m 召回；SOR 默认关闭是有原因的 |
| P3 | 同机点云/图像评估 UDPROS | 待做 | 可能降低大消息 TCP 重传尾延迟 | 中 | ROS1 UDPROS 会丢包、有大小限制，点云丢帧比慢更危险 |
| P3 | 控制侧延迟补偿与预测控制 | 部分已有：曲率前馈、速度自适应 lookahead、规划曲率限速 | 补偿感知-规划滞后，高速弯道更稳 | 高 | 安全关键；错误预测比 10 Hz 更危险 |
| P3 | GPU 点云流水线 | 待做 | 仅当 CPU 上 FGS+聚类重新成为主瓶颈时才值得 | 高 | 新依赖、实车 GPU 与视觉争用 |

下面按通信、调度、感知、控制、内存五个方向展开。每一节内部也按先易后难排列。

## 5. 通信层

### 5.1 TCPROS 与 UDPROS

**已实现：** 全栈走 ROS1 默认 TCPROS。仓库内没有任何 `UDPROS` / `TransportHints` 用法。车辆底盘与 INS 已经是独立 UDP（`vehicle_interface_ros` 的 `UDPSocket`），属于车载协议层。

**待做：**

- 改动点：仅在确认 TCP 重传或大消息阻塞之后，对 `/velodyne_points`、`/resize_img_out` 这类大消息做 UDPROS 对照实验。订阅端使用 `ros::TransportHints().udp()`，launch 里不要默认打开。
- 预期收益：同机、无丢包时，大消息尾延迟可能下降。仓库没有 UDPROS 对照数据，收益待测。
- 改动成本：中。要改订阅代码或增加可切换参数，并准备丢包观测。
- 风险：高。点云/图像丢一帧会直接造成感知空洞；ROS1 UDPROS 还有报文大小限制。控制、PathLimits、检测结果应继续使用 TCPROS。

同机部署时，优先做第 5.3 节的消息瘦身和第 5.4 节的 `tcpNoDelay`，UDPROS 放在最后。

### 5.2 序列化

**已实现：**

- 发布侧复用 `sensor_msgs::PointCloud2` 缓冲。
- 诊断有独立 helper，频率 1–2 Hz。

**待做（高优先级）：**

1. **检测消息瘦身**
   - 改动点：`src/perception_ros/src/lidar_cluster_ros.cpp` 的 `publishOutput`；`src/autodrive_msgs/msg/HUAT_ConeDetections.msg`；定位 `LocationNode::ToCore`；规划高速路径消费的是 `HUAT_ConeMap`。
   - 具体做法：增加参数，例如 `publish/include_cluster_clouds`（默认对主链路 false）。主链路只发 `points` / bbox / `confidence` / `obj_dist` / `track_ids` / `color_types`。可视化或调试再打开簇云。`cone_detection_adapter` 合并颜色时本来就只改 `color_types`，不依赖 `pc[]`。
   - 预期收益：少做每锥一次 `toROSMsg`，并显著减小跨进程 payload。2026-01 报告的 251127.627 bytes/帧是含点云时的量级，瘦身后的新数字要重测。
   - 改动成本：中。消息字段可留空以保持兼容，但所有读者要容忍空 `pc`。
   - 风险：`fsd_visualization`、离线点云工具、依赖 `pc_whole` 的旧脚本会看不到簇。需要列读者清单。

2. **中间点云按需发布**
   - 改动点：同一 `publishOutput`。在 `toROSMsg` 之前检查 `passthrough_pub_.getNumSubscribers()` 等，模式与已有 debug marker 相同。
   - 预期收益：无 RViz、无 `rostopic echo` 时，去掉三路中间云的转换与发布。转换成本待测。
   - 改动成本：低。
   - 风险：低。有订阅者时行为不变。

3. **融合缓存避免整消息反复拷贝**
   - 改动点：`pushRawFrame` 把整个 `HUAT_ConeDetections` 拷进 `fusion_raw_cache_`（深度 100）。消息瘦身后这次拷贝会一起变便宜；也可改为 `ConstPtr` 缓存。
   - 预期收益：融合开启时降低每帧额外拷贝。
   - 改动成本：低到中。
   - 风险：缓存生命周期必须长过 adapter holdoff。

### 5.3 Nodelet 零拷贝与指针传递

**已实现：** LiDAR 聚类是 nodelet，event_driven 下回调内处理。进程内从 ROS 消息到 PCL 仍要 `fromROSMsg`，这是驱动消息格式决定的，nodelet 消不掉这一次转换。

**待做：**

- 改动点：
  - `src/perception_ros/launch/lidar_cluster.launch`：目前 manager 只 load 聚类 nodelet。
  - `src/fsd_launch/launch/subsystems/perception.launch`：`cone_detection_adapter_node` 独立进程。
  - 可选：把 adapter 做成 nodelet，load 进同一 manager；若 velodyne 驱动也支持 nodelet，再考虑把驱动放进同一 manager，才能让 `/velodyne_points` 走进程内指针。
- 预期收益：adapter 与聚类同进程后，raw/fused 检测可走 nodelet 零拷贝，少一次约 251 KB 量级（瘦身前）的序列化。驱动不在同一 manager 时，点云入口仍是 TCPROS。
- 改动成本：中到高。要补 nodelet XML、launch、以及独立节点回退，避免破坏现有 `cone_detection_adapter_only.launch`。
- 风险：同一进程内一个 nodelet 崩溃会带走 adapter；调试时 `rosnode` 边界变化。必须保留独立 node 启动方式。

在消息瘦身完成前，把 adapter 并进 nodelet 的收益会被大 payload 放大，但实施顺序仍建议先瘦身、再合并进程，因为瘦身对定位、规划、可视化所有读者都有效。

### 5.4 队列长度

当前关键队列（代码默认值）：

| 位置 | 队列 | 含义 |
| --- | --- | --- |
| `lidar_cluster_ros.cpp` 点云订阅 | 2 | 只留很短的输入积压，合理 |
| 同文件 detections / fused 发布 | 10 | 检测结果 |
| 融合 `message_filters` | `fusion/sync/queue_size` 默认 20 | 为近似时间同步留窗口 |
| 视觉图像订阅（Python） | 1 | 已按“只要最新帧”设置 |
| 视觉图像订阅（C++） | 1 | 但回调内同步推理，队列 1 仍会在推理期间堵住 spinner |
| 控制 PathLimits 订阅 | 100 | 控制只有 10 Hz，队列 100 会留下大量过期路径 |
| 控制命令发布 | 1000 | 命令很小，但 1000 没有必要 |
| 车辆接口命令订阅 | 1 | 合理，只要最新命令 |
| 定位锥桶 / INS | 10 | 可接受 |
| 高速规划 sync | 10，最大间隔 100 ms | 与 10 Hz 雷达同量级 |
| adapter raw/fused 订阅 | 10；flush timer 100 Hz | holdoff 到期靠 100 Hz timer 冲刷，最坏再叠加约 10 ms |

**待做：**

- 改动点：`control_node.cpp` 的 PathLimits `queue_size` 100 → 1 或 2；命令发布 1000 → 1 或 10。直线规划 `line_detection_node.cpp` 的 sync subscriber 已是 1，可保持。
- 预期收益：控制侧只使用最新路径，避免 10 Hz 消费跟不上时处理旧 PathLimits。
- 改动成本：低。
- 风险：队列为 1 时，若回调被诊断或文件检查拖住，可能丢中间路径；对控制而言丢旧路径通常是正确行为。

视觉 Python 订阅没有设 `buff_size`。`cone_visualizer.py` 对图像使用了 `buff_size=2 * 1280 * 1024 * 3`。图像默认 TCP 缓冲偏小时，可能出现接收阻塞。可给 `vision_node_py` 图像订阅补上足够 `buff_size`，改动成本低。

### 5.5 tcpNoDelay

**已实现：** 无。全仓库没有 `tcpNoDelay`。

**待做：**

- 改动点：对小且频繁的话题在订阅端加 `ros::TransportHints().tcpNoDelay()`：
  - `/vehicle/cmd`
  - `/planning/pathlimits`、`/planning/pathlimits_v2`
  - `/localization/car_state`
  - `/perception/decision/detections`
  - `/perception/vision/detections`
- 点云和图像保持默认（Nagle 对大包影响较小）。
- 预期收益：小消息少一次 Nagle 合并等待。具体毫秒数仓库未测，需用 `planning_to_control_mean_ms` 和 `e2e_latency_mean_ms` 对照。
- 改动成本：低。
- 风险：低。小包增多，CPU 略增。不要对点云默认打开，除非测量证明有收益。

## 6. 节点调度

### 6.1 回调队列与 spinner 线程

**已实现：**

- LiDAR 聚类 event_driven：`ros::spin()` 或 nodelet 回调线程直接处理。
- 视觉 Python：订阅回调只入最新帧，推理在独立 worker 线程。
- 车辆接口：UDP 收包在独立线程，命令下发在 ROS 回调。

**待做：**

1. **C++ 视觉不要在回调里跑 1152 ONNX。**  
   改动点：`src/vision_ros/src/vision_node.cpp` 的 `imageCallback` / `processFrame`。对齐 Python：回调只存最新帧，worker 推理；补上 `skip_heavy_if_newer_pending`。  
   收益：避免单线程 `ros::spin()` 被一次完整推理堵住，图像队列即使为 1 也不会把节点卡死在旧帧上。  
   成本：中。  
   风险：与 Python 行为对齐前，C++ 默认路径的时序会变。

2. **控制节点不要用 10 Hz `spinOnce` 作为唯一节拍。**  
   改动点：`control_node.cpp` 主循环。可选方案：
   - 方案 A：提高 `ros::Rate`，并增加参数 `control_rate_hz`。
   - 方案 B：PathLimits / CarState 回调里在数据齐全时直接 `ComputeOutput`，定时器只负责超时停车和“无新路径时按最新状态重算”。
   - 方案 C：`ros::AsyncSpinner(2)`，把命令计算与诊断/文件检查分开。  
   收益：路径一到就能出命令，不必等到下一个 100 ms 周期。  
   成本：中。  
   风险：安全关键。回调里直接发命令要重新审查 `stopped_`、超时、转向速率限制的互斥。未授权前只允许在仿真回放里做。

3. **定位 `main.cpp` 的 50 Hz `spinOnce` 循环。**  
   定位工作已在 `coneCallback` / INS 回调中完成，50 Hz 循环主要是取回调。可改为 `ros::spin()`，或保留循环但把频率参数化。  
   收益：少一层最多 20 ms 的取回调等待。  
   成本：低。  
   风险：低。需确认没有依赖该循环的周期任务；当前 `main.cpp` 循环体只有 `spinOnce`。

4. **规划 pipeline 默认 20 Hz `spinOnce`。**  
   高速模式规划已在 `HighSpeedSyncCallback` 完成，`SpinOnce` 只发入口诊断。直线/八字则在 `RunOnce()` 里真正跑算法，默认 10 Hz（`line_detection_node.cpp` / `skidpad_detection_node.cpp` 的 `loop_rate` 默认 10）。  
   待做：直线/八字在 sync 回调里直接规划并发布，或把 `loop_rate` 提到与雷达同量级并参数化。  
   收益：加速/八字任务少最多约 100 ms 规划等待。  
   成本：中。  
   风险：`hold_on_sparse_cones`、终点检测等按周期写的逻辑要一起改。

本仓库没有使用自定义 `CallbackQueue`。在引入多 spinner 之前，先把重活移出回调，比先拆队列更划算。

### 6.2 合并定时器

当前与主链路延迟相关的定时器/周期：

- adapter `flush_rate_hz` 默认 100 Hz：holdoff 到期后最多再等约 10 ms。
- 控制 10 Hz：主延迟来源之一。
- 规划 pipeline 20 Hz：高速模式几乎只影响诊断。
- 诊断 1–2 Hz：可忽略。
- 视觉 `loop_rate: 30` 写在 yaml 里，但 Python 节点实际是 worker + `rospy.spin()`，C++ 也是 `spin()`，该参数当前未充当推理节拍。

**待做：**

- adapter 在 `HandleRaw` 时若 fused 已到则立即合并（已经如此）；对“确定本帧不会再有 fused”的情况，不必等到 holdoff。例如视觉超时、话题无连接、或本帧 LiDAR 已判定无相机。这能把 0.12 s 空等变成接近 0。
- 控制若改为事件触发，保留一个较低频率的 timer 专做 `input_timeout_sec` / `pose_timeout_sec` 看门狗，避免把安全停车绑在路径回调上。
- 不要把诊断 timer 和主算法 timer 合成一个高频循环。

### 6.3 避免轮询

**已实现：** LiDAR 默认不再 10 Hz 轮询。`legacy_poll` 仍以 10 Hz 跑 `RunOnce()`，只处理 `last_seq_` 变化的帧，雷达 10 Hz 时问题不大，但会引入最多约 100 ms 对齐等待，应保持默认关闭。

**待做：**

- 控制 10 Hz 轮询是当前最大的调度延迟，见第 8 节。
- 直线/八字规划 10 Hz 轮询，见上文。
- `vehicle_interface` 的 100 Hz `spinOnce` 循环可以改成 `spin()`，因为命令已在回调里发送。收益是少一次无意义周期；成本低。注意该节点同时有 UDP 线程，改 spinner 时不要堵住收包线程。
- 车辆接口在每帧状态和每条命令上 `ROS_INFO_STREAM` 打印转向/踏板。实车高频时这是可测的 I/O 开销。改动点：`src/vehicle_interface_ros/src/Node.cpp`，改为 throttle 或 DEBUG。成本低，风险低。

## 7. 感知流水线

### 7.1 已实现、不要重复建设

- event_driven 聚类。
- FGS 地面分割、CropBox ROI、强度滤波默认开启、地面后自适应体素、FEC 聚类。
- SOR 默认关闭。`StatisticalOutlierRemoval` 的 `mean_k` 默认 50，一旦打开会在降采样后的云上做 k 近邻，成本明显高于当前默认路径。除非测量证明必须靠 SOR 压噪，否则保持关闭。
- 视觉 latest-frame、skip heavy、CUDA 优先、图优化、2 个 intra-op 线程。
- 融合预算已按任务拆开，trackdrive 为 0.12 s。

### 7.2 异步推理与流水线重叠

**已实现：** Python 视觉推理与 ROS 回调异步。LiDAR 与视觉是两个进程，本身并行。

**待做：**

- 先修正第 3.3 节的视觉话题，否则异步推理再快也进不了 fusion。
- C++ 视觉补齐与 Python 相同的 latest-frame worker。
- LiDAR 回调当前在 `seq_mutex_` 下做完整 `Process()`。若单帧处理时间接近 100 ms，下一帧会在订阅队列（长度 2）里等待。应用 `perf_stats_enable:=true` 看当前 FGS 路径的 `t_total_ms`。若 P95 接近或超过雷达周期，再考虑“回调只收最新云，工作线程处理”的双缓冲；这会改变现有“回调内处理完再返回”的时序，成本中到高。
- 融合 `message_filters` 队列 20、近似同步。视觉慢时，同步器会留下旧对。可在视觉延迟降下来之前，评估把融合改为“LiDAR 帧到了就用时间戳最近且年龄小于 budget 的视觉结果”，避免同步器再引入一层等待。改动点：`lidar_cluster_ros.cpp` 融合订阅与 `syncPairCallback`。成本中，风险是配准变松。

### 7.3 GPU 流水线、量化、TensorRT

**已实现：**

- Python ONNX 在检测到 `CUDAExecutionProvider` 时使用 GPU。
- yaml 声明 `use_fp16: true`，`backend_type` 注释含 `tensorrt`。

**未实现：**

- C++ `OnnxBackend::initialize` 不启用 CUDA，也不读 `use_fp16`。
- `createBackend("tensorrt")` 返回空。
- 仓库没有 INT8 校准流程，也没有 TensorRT engine 构建脚本。
- `docs/plans/2026-03-11-vision-dual-backend-design.md` 明确把 TensorRT 排除在当时范围之外。
- `docs/plans/2026-02-25-vision-module-design.md` 把 “ONNX → TensorRT FP16” 写成目标，代码未跟上。

**待做（按成本递增）：**

1. **先测当前默认 Python+CUDA 的 `inference_stage_ms`。** 470–480 ms 来自 2026-03 设计文档，实施前要在目标机器上重测，确认瓶颈是否仍在推理阶段。
2. **输入尺寸。** `vision.launch` 的 `lightweight` 模式把输入降到 320×320，但 mission 默认 `vision_mode:=standard`，即 1152×1152。可增加 640 或 800 的中间档，用颜色/召回回归决定。改动点：`vision_base.yaml`、mission overlay、`vision_track.yaml`。成本低，风险是远距小锥漏检。
3. **C++ 后端补 CUDA EP**，与 Python 对齐。成本中，需要带 CUDA 的 onnxruntime。
4. **把 C++ 路径的 latest-frame / skip 补齐后，再比较 `vision_impl:=cpp` 与 `py`。** 不要在 C++ 仍同步阻塞、且无 CUDA 时，直接把默认改成 cpp。
5. **TensorRT FP16：** 新增 `vision_core` TensorRT backend，离线把现用 `yolo26l_48g/weights/best.onnx` 编成 engine。成本高，依赖实车 GPU 与 TensorRT 版本。
6. **INT8 量化：** 需要校准集和精度回归，放在 FP16 之后。

GPU 点云（地面分割/聚类）目前没有代码。2026-01 旧报告里地面分割是热点，但那是 FGS 成为默认之前的记录。先用当前 `perf_stats` 看 FGS 的 `t_ground_ms`，再决定要不要做 GPU 点云。

### 7.4 降采样与离群滤波成本

**已实现：** 距离自适应体素默认开启；SOR 默认关闭；地面分割在全密度 ROI 云上做，降采样只作用于非地面点。这是用地面分割成本换 `min_z` 质量的明确取舍。

`DistanceAdaptiveVoxelFilter` 每帧新建 near/far 两朵临时云，做两次 `VoxelGrid`，再合并。`near_leaf=0.08` 大于 `far_leaf=0.03`，近处更狠、远处更保守，符合远距召回目标。

**待做：**

- 用 `perf_stats` 分别打开 `t_pass_ms` / `t_ground_ms` / `t_cluster_ms`。`lidar_base.yaml` 里 `perf_stats_enable` 默认 false，测量时临时打开，不要把默认改成真。
- 若 `t_pass_ms` 仍小，不要为了速度去增大 `far_leaf`。`docs/modules/perception/lidar_pipeline_analysis.md` 已把 50–70 m 召回当作有效输出区，远处体素变大 first 伤的是这段。
- 若聚类成为热点，优先调 `cluster/fec/quality`（当前 0.3，越小越快）和分段 `cluster_tolerance`，并用现有感知回归门禁看召回；SOR 保持默认关闭。
- `filters/sor/enable` 保持 false。若某条赛道必须开 SOR，先把 `mean_k` 从 50 降下来做 A/B，并记录耗时。
- `roi/track/x_max` 已从 50 扩到 70，分析文档记录 p50 延迟 +2.95 ms。不要为了回到 12.51 ms 而缩回 50 m，除非任务明确放弃远距锥。
- A13 overlay 打开了 `imu/distortion/debug/publish_debug_info: true`。`distortion_compensator_v2.cpp` 在有订阅者时才发 debug 云，但 debug 开关本身仍可能增加补偿路径上的记录。实车测速时应关掉 debug。畸变补偿是否启用是精度问题：base 默认 `imu/distortion/enable: false`，A13 overlay 把 `imu/enable` 设为 true。高速时补偿主要影响点云质量，速度优先级低于第 4 节的 P0 项。

## 8. 控制环

### 8.1 提高控制频率

**现状：**

- `control_node` 主循环固定 10 Hz。
- 规划高速模式按同步后的地图帧发布 PathLimits；`planning_pipeline_node` 的 20 Hz 循环不负责高速规划本身。
- 车辆接口 100 Hz 取 ROS 回调，命令在回调里立即 UDP 发出。因此 10 Hz 控制是命令更新率的上限。
- 转向速率限制 `steering_delta_max`（`param.yaml` 默认 0.5）在 `control_node.cpp` 里按**每个控制周期**限幅，没有乘以周期时间。
- 油门 PID 的积分 `veloc_integra_ += error` 按 tick 累加，没有乘 `dt`。转向积分默认 `angle_ki: 0.0`，提高频率对转向积分影响较小；油门积分会随频率变。

**待做：**

- 改动点：`control_node.cpp` 主循环；新增 `control_rate_hz`（launch / `param.yaml`）；同步修改按 tick 解释的积分与 `steering_delta_max`，改为按秒。
- 建议步骤：仿真 20 Hz → 50 Hz，记录 `e2e_latency_mean_ms`、`planning_to_control_mean_ms`、转向指令频谱。确认 PID 与速率限制已按秒重标定后，再考虑实车。
- 预期收益：把控制取样等待从最多约 100 ms 降到对应周期。这是调度层收益，不缩短感知推理。
- 改动成本：中，但安全验收成本高。
- 风险：高。频率变化会改变现有 10 Hz 下调出来的 `angle_kp`、`steering_delta_max`、油门积分。`AGENTS.md` 将控制命令路径列为安全关键面。

车辆接口已经按命令到达立即下发，提高控制频率后，底盘侧不需要再改 UDP 发送路径。需要确认 VCU 能接受 20–50 Hz 命令。

### 8.2 预测控制

**已实现：**

- Pure Pursuit + 速度自适应 lookahead（`lookahead = kv * v + kl`，再夹到 min/max）。
- 曲率前馈 `curvature_ff_gain` 默认 1.0。
- 滑移角补偿默认开启。
- 规划侧 `curvature_lookahead_m`（高速默认 5.0 m）用前方曲率限速。

这些已经在用路径几何做短时预判。

**待做：**

- 在提高控制频率并完成延迟测量之前，不上 MPC。当前更缺的是“命令是否在用最新路径”。
- 若 e2e 延迟稳定且可测，可在 `control_core` 增加基于 `car_state` 速度/横摆角速度的短时姿态前推，把 PathLimits 从传感器时刻推到控制时刻。改动点：`controller_base.cpp` 的路径跟踪入口，输入增加延迟估计（可用 PathLimits `header.stamp` 与当前时间差）。
- 预期收益：高速时减少“按过时车姿追过时路径”的滞后。收益取决于实测 e2e，仓库尚无当前主链路 e2e 汇总。
- 改动成本：高。
- 风险：高。预测错误会直接变成错误转向。必须可开关，默认关闭，并保留现有超时停车。

### 8.3 延迟补偿

**已实现：**

- PathLimits 同时带 `header.stamp`（传感器时间）和 `stamp`（规划发布时间）。控制用前者算 e2e，用后者算 planning-to-control。
- 实车 e2e 超过 100 ms 会告警并计数。
- 定位锥桶回调用检测时间戳插值 INS。

**待做：**

- 先把 adapter holdoff、控制 10 Hz、视觉 470 ms 这三项延迟拆开测：`rostopic echo /perception/decision/trace` 看 `wait_ms` 与 `reason`；控制诊断看 `e2e_latency_*` 与 `planning_to_control_*`。
- 控制侧补偿应使用已经存在的双时间戳，不要再引入第三套时间。
- 融合预算不要为了“少等”盲目降到 0。`2026-03-08-legacy-budget-default-015-design.md` 记录过：0.08–0.12 s 会明显减少 late fusion。trackdrive 现在用 0.12 s，是延迟和融合之间的折中。视觉加速后，再考虑是否下调。

## 9. 内存与缓存

### 9.1 内存池

**已实现：** `PointCloudPool` 类、全局单例、单测、使用文档。`lidar_cluster::init()` 预分配若干成员云。聚类输出会复用 `output->cones_cloud`。

**待做：**

- 改动点：
  - `lidar_cluster_ros.cpp`：`use_point_cloud_pool_` 目前只打日志。要么删掉这个假开关，要么在 `pointCallback` / core 临时云处真正 `acquire`。
  - `utility.cpp`：`DistanceAdaptiveVoxelFilter`、`PostGroundFilter`、分段聚类的 `new pcl::PointCloud`。
  - `fast_ground_segmentation.cpp`、`lidar_cluster_core.cpp` 中每帧新建的 filtered/cluster 云。
- 预期收益：降低分配器抖动和偶发尾延迟。平均耗时收益必须在接通后测量。集成文档里的 8% / 27% 是预期，`perf_reports` 中没有对应结果。
- 改动成本：中。PCL 大量 API 持有 `PointCloud::Ptr`，池对象的 deleter 必须保证点云在算法用完后才归还。
- 风险：中。错误归还会造成悬空点云，表现为偶发空检测或崩溃。先在单线程 event_driven 路径接通，再考虑 `thread_safe`。
- 默认建议：接通并测得收益之前，保持 `use_point_cloud_pool: false`，避免“开关打开但行为不变”。

### 9.2 预分配与复用

**已实现：** core `init()` 预分配；发布消息缓冲复用；`SetInputCloud` 移动语义；视觉 latest-frame 只留一帧。

**待做：**

- `DistanceAdaptiveVoxelFilter` 把 near/far 云做成 `lidar_cluster` 成员，帧间 `clear()` 复用容量。
- 分段聚类的 `cloud_segments_array` 同样改为成员缓存。
- 视觉 Python `_detect_onnx` 每帧 `resize` + `blobFromImage`，可预分配 blob 缓冲；相对 470 ms 推理这是次要项，放在推理加速之后。
- C++ `OnnxBackend::preprocess` 同样每帧新建 `resized` / `blob`。
- 融合 raw cache 深度 100，保存完整检测消息。消息瘦身后内存占用会下降；也可把 `fusion_max_cache_size` 降到与 holdoff 窗口匹配的数量（例如 20，与 sync queue 一致）。

### 9.3 避免拷贝

**已实现：**

- 点云进入 core 时走 move 重载（const 重载仍保留深拷贝，move 重载接管所有权）。
- 定位 `ToCore` 不拷贝 `pc[]`。

**仍在发生的拷贝：**

1. `fromROSMsg`：ROS 字节到 PCL，无法避免，除非驱动直接给 PCL（需要驱动 nodelet 同进程）。
2. `publishOutput` 对中间云和每锥 cluster 做 `toROSMsg`。
3. adapter `HandleRaw(*msg)` 再拷一份消息。
4. 控制 `PathLimitsCallback` 把路径点逐个拷进 `std::vector<control_core::Position>`。路径点很少，对主链路耗时影响有限。
5. 视觉 `imgmsg_to_cv2` 默认可能拷贝图像；C++ 路径已用 `toCvShare`。Python 可评估 `imgmsg_to_cv2` 与共享拷贝的差异，收益待测。

优先做第 5.2 节的消息瘦身和按需发布，这两项同时减少序列化和 `toROSMsg` 拷贝。内存池解决的是分配，不自动消除拷贝。

## 10. 建议实施顺序

1. **测量基线（不改算法）。**  
   打开感知 `perf_stats_enable`，跑现有回放报告脚本，记录：当前 FGS 路径 `t_total_ms`、视觉 `inference_stage_ms`、adapter `wait_ms`/`reason`、控制 `e2e_latency_mean_ms`。确认融合是否在订阅 `/vision/detections`。
2. **P0 配置与消息：** 修正视觉话题；中间点云按订阅发布；主链路检测消息可选去掉簇云。
3. **P0/P1 调度：** 控制频率参数化并在仿真提高；直线/八字规划减少 10 Hz 轮询；定位改为 `spin()`。
4. **P1 视觉：** 重测推理；必要时降输入尺寸；C++ 补 CUDA 与 latest-frame 后再比较 `vision_impl`。
5. **P1 通信细节：** 小消息 `tcpNoDelay`；控制队列收到 1–2；实车关闭 RViz/viz/debug。
6. **P2：** nodelet 合并 adapter；接通 PointCloudPool；按新的 `perf_stats` 决定是否动 leaf / FEC。
7. **P3：** UDPROS、TensorRT/INT8、延迟补偿/预测控制、GPU 点云。每一项都要单独测量，不与前面的 P0 绑在一次变更里。

## 11. 验证建议

文档任务本身不跑运行时。后续每项代码改动按 `AGENTS.md` 的范围匹配验证：

- 感知算法或消息字段：`catkin run_tests perception_core` / `perception_ros`，并跑颜色语义回归，不放宽阈值。
- 视觉：`src/vision_ros/test/test_backlog_runtime.py` 以及现有 replay report。
- 控制频率或延迟补偿：`control_core` 单测 + 仿真回放；实车前单独做安全验收。
- 端到端：`roslaunch fsd_launch trackdrive.launch simulation:=true bag:=...`，同时记录 adapter trace、视觉诊断和控制 e2e 字段。
- 性能对比只使用同一机器、同一 bag、同一 `perf_stats` 窗口；把新数字写入 `perf_reports/`，不要回填到本文除非重新修订。

## 12. 明确不在本文展开的事项

- 不把 `legacy_poll` 重新设为默认。
- 不建议为了速度关闭输入防御、时间戳检查或控制超时停车。
- 不把 `PointCloudPool` 文档中的预期百分比写成已实现收益。
- 不把 2026-01 的 34.906 ms 聚类总时间写成当前 FGS 路径的现状。
