# Gazebo 11 刚体动力学、机载 360° 激光雷达与多房间公开地图闭环仿真指南

本目录（`gazebo_sim/`）在**不改动 `from_scratch/` 原目录任何一行代码**、**严格保持原论文形式化理论框架（假设 A1–A8、引理 1–2、定理 1–3）且不引入任何工程 `if-else` 状态机**的前提下，完成了四模块无通信机会式视线（LOS）连通回收控制器的**纯理论平滑化重构**，并在 **6 个公开多房间建筑 Gazebo 11 三维物理世界**（严格排除迷宫类地图）中完成了刚体动力学与实时 360° 激光雷达闭环验证。

---

## 1. 小车三维 CAD 模型、刚体动力学与传感器（`urdf/los_diff_robot.urdf.xacro`）

| 类别 | 参数 | 数值 | 说明 |
| :--- | :--- | :--- | :--- |
| **原版三维 CAD 外观** | `LEAP_ROS` 实车部件网格（`meshes/leap_*.stl`） | `155 × 162 × 155 mm` | 直接由 `小车模型_20261224.zip` 提取实车上盖+主体（`leap_shell.stl`）、驱动轮+万向轮+深度相机+超声（`leap_hardware.stl`）及顶部激光雷达（`leap_lidar.stl`），Gazebo 与 RViz 同步显示（蓝车为领导者 `robot_0`，橙车为跟随者 `robot_1..N-1`） |
| **几何碰撞包络** | 圆盘光滑碰撞外包络半径 `body_radius` | `0.10 m` | 对齐实验平台文档 `U12` 底盘尺寸，碰撞外包络半径与论文 $r_{\mathrm{body}} = 0.10\,\mathrm{m}$ 严格一致 |
| **前视偏置点** | 微分同胚前视距离 `lookahead` | `0.07 m` | $q_i = p_i + 0.07 t_i$ |
| **驱动轮尺寸** | 轮半径 `wheel_radius`（轮径 `65 mm`） / 轮距 `wheel_separation` | `0.0325 m` / `0.1317 m` | 与 `多车实验平台总体架构与参数_20261226.docx` 固件运动学参数完全一致 |
| **刚体质量与惯量** | 整车总质量 / 转动惯量 `izz` | `1.355 kg` / `0.0056 kg·m²` | 底盘 `1.245 kg`（低重心 `z = 0.037 m`）+ 双驱动轮（`2 × 0.055 kg`）+ 前后无摩擦支撑球轮 |
| **接触与电机动力学** | 轮胎摩擦 `mu1, mu2` / 轮扭矩上限 | `1.25` / `8.0 N·m` | `libgazebo_ros_diff_drive.so` `50 Hz` 闭环差速驱动 |
| **机载激光雷达** | 360° 射线传感器（`libgazebo_ros_laser.so`） | `600` 线，`15 Hz`，高斯噪声 `0.004 m` | 安装于车顶上方无遮挡光心 `z = 0.180 m`；跟随车**完全无全局地图**，实时由 `/robot_i/scan` 计算壁面净空、$C^\infty$ 平滑法向与遮挡枢轴 |
| **多 Gazebo 进程隔离** | `ROS_MASTER_URI` / `GAZEBO_MASTER_URI` / `IGN_PARTITION` | `11641` / `11642` / `los_retrieval_11642` | 同时隔离经典 `gazebo::transport` 与 Gazebo 11 `ignition-transport` UDP 组播（`10317/10318`）及独立 `<world name="los_<scene>_world">`，彻底杜绝与本机后台其他 `gzserver` 任务串扰 |

---

## 2. 纯理论框架内的协同扩视场、窄门腾位与过门流畅度优化（`theory_refined_controller.py`）

1. **领导者自适应走廊安全管道二维扩视场 CBF-QP**（`solve_leader_2d_tube_widening_cbf_qp`）：升级为统一二维前视偏置点 $q_0 = p_0 + \ell t_0$ CBF-QP，根据走廊局部净空自适应计算安全管道半径 $r_{\mathrm{tube}}(s_0)$（窄门自动收紧居中，宽走廊拐角允许横向借外道），沿路径法向 $n_{\mathrm{path}}^\perp(s_0)$ 主动外摆敞开门内透视张角并平滑调节前向线速度 $v_0 \in [0, \bar v_0]$。
2. **基于局部空间宽窄差 $\Delta d_{ij}^{\mathrm{clear}}$ 的零通信拐角预扩视场与窄门出口腾位**（`compute_smooth_follower_transport`）：利用本地激光测得的 $\Delta d_{ij}^{\mathrm{clear}} = d_{\mathrm{obs}}(p_i) - d_{\mathrm{obs}}(\widehat p_j^{(i)})$，使已驶出门外宽阔区的前车单向激活外圈扩角项 $u_{ij}^{\mathrm{widen}}$ 与 $C^\infty$ 光滑斜向腾位项 $u_{ij}^{\mathrm{clear}}$，彻底消除前车停在门槛正前方造成的“堵门效应”。
3. **消除门角 $\chi_\ell \to 0$ 对可见性枢轴的误抵消 + 分层非对称护边 CBF**（`compute_witness_decoupled_lgg`、`build_refined_local_cbf_constraints`）：无见证割边恒保持单位权重（**Lemma 1 & Theorem 2**），并在保持硬连通屏障 $h_{ij}^{\ell,\mathrm{hard}} \ge 0$ 严格零松弛不变的同时，为宽阔区小车叠加空间宽窄自适应协同预扩屏障 $h_{ij}^{\ell,\mathrm{coop}}$，提前分担窄门内同伴的护边压力。
4. **严格对齐引理 2 第 4 款的逐点偏置视线裕度与良态正定二维黎曼度量**（`_exact_lemma2_offset_los_geometry`、`solve_metric_offset_unicycle_cbf_qp`、`smooth_nominal_to_body_rates`）：消除窄门内旋转锁死与静止附近 $\operatorname{atan2}(0,0)$ 奇异跳变。
5. **机载激光雷达 $C^\infty$ Boltzmann/LSE 平滑法向场**（`LidarLocalScene`）：直接复用论文模块一软极小凸组合算子计算光滑壁面外法向（$\beta_{\mathrm{scan}} = 65\,\mathrm{m}^{-1}$），8 车全连通团（$K_8$）单步总耗时 `< 4 ms`（稳定锁定 `20 Hz` 控制频率）。

---

## 3. 支持的 11 个公开房间建筑与密集森林/柱林 Gazebo 世界（原版 1:1 对齐，零迷宫地图）

| 场景名称 `scene` | 地图类型与来源 | 空间尺度 | 编队规模 |
| :--- | :--- | :---: | :---: |
| `office` | CURE 多房间办公楼（`~/hunter_ws/src/CURE1/cure_planner/worlds/office.world`） | `30 × 22 m` | `8` 车（`1 L + 7 F`） |
| `willowgarage_west` | OSRF 官方 Willow Garage 总部完整大楼 — 西翼多办公室（`/usr/share/gazebo-11/worlds/willowgarage.world`） | `59 × 46 m` | `8` 车（`1 L + 7 F`） |
| `willowgarage_east` | OSRF 官方 Willow Garage 总部完整大楼 — 东/北翼办公室与会议厅（`/usr/share/gazebo-11/worlds/willowgarage.world`） | `59 × 46 m` | `8` 车（`1 L + 7 F`） |
| `ward_clinic` | 公开 `gazebo_maps` 七病房医疗门诊楼（`exploration_complex/2dmap.world`，敞顶保留原版材质） | `48 × 30 m` | `8` 车（`7` 间病房各 `1 F`） |
| `turtlebot3_house` | ROBOTIS 官方 TurtleBot3 House 四居室住宅（`XTDrone/sitl_config/worlds/indoor2.world` 原版 `<state>` 位姿） | `16 × 11 m` | `6` 车（`1 L + 5 F`） |
| `aws_hospital` | AWS RoboMaker 官方多病房医院大楼（`Dataset-of-Gazebo-Worlds.../worlds/hospital/hospital.world`） | `25 × 56 m` | `8` 车（`1 L + 7 F`） |
| `robocup_indoor` | 公开 RoboCup 室内大厅与右侧三间分隔办公室（`robocup_indoor.world` 原版 `<state>` 位姿） | `11 × 8 m` | `6` 车（`1 L + 5 F`） |
| `forest` | CMU 公开探索基准真实三维森林（`342` 棵三维橡树+松树，保留完整绿叶树冠+树干+草地） | `150 × 150 m` | `8` 车（`1 L + 7 F`） |
| `forest_thin` | CMU 真实三维树干森林俯视版（`342` 棵三维橡树+松树树干，去除顶部遮挡树冠方便正上方全局俯视） | `150 × 150 m` | `8` 车（`1 L + 7 F`） |
| `barn_mid` | UT Austin ICRA BARN 公开密集避障基准柱林（`barn_mid_w195.world`，`245` 根高密度离散圆柱） | `4.5 × 9.6 m` | `7` 车（`1 L + 6 F`） |
| `ego_swarm_8` | 浙大 FAST-Lab `EGO-Swarm` 圆柱阵森林（`ego_swarm_8.world`，`12` 根大圆柱离散障碍场） | `20 × 20 m` | `8` 车（`1 L + 7 F`） |
| `obstacles` | 原论文非凸柱体拐角基准场（用于冗余弦释放快速观察） | `6.6 × 6.0 m` | `7` 车（`1 L + 6 F`） |

---

## 4. 一键启动方式（自动使用独立端口，绝不干扰本机已有 ROS/Gazebo 进程）

### 方式 A：打开 Gazebo 11 三维可视化界面 + RViz 实时 3D 小车与拓扑监控
```bash
cd /home/c216/lwa/rl/拓展/LOS_Connectivity_Retrieval_Complete_Package/gazebo_sim

# 任选下列房间类建筑场景启动（第 2 参数 true/false 控制 RViz，第 3 参数 refined/legacy 切换控制器，可选第 4 参数 true 先暂停静态预览地图与小车）：
./run_gazebo_gui.sh office true refined
./run_gazebo_gui.sh willowgarage_west true refined
./run_gazebo_gui.sh willowgarage_east true refined
./run_gazebo_gui.sh ward_clinic true refined
./run_gazebo_gui.sh turtlebot3_house true refined
./run_gazebo_gui.sh aws_hospital true refined
./run_gazebo_gui.sh robocup_indoor true refined

# 若希望启动后先暂停（不跑车），方便先核对 Gazebo 与 RViz 地图及 3D 小车模型：
./run_gazebo_gui.sh ward_clinic true refined true
```

### 方式 B：后台无头并行运行多随机种子定量基准测试并自动生成全套图表与 GIF
```bash
cd /home/c216/lwa/rl/拓展/LOS_Connectivity_Retrieval_Complete_Package/gazebo_sim

# 单场景快速验证
./run_gazebo_headless.sh office 0 refined

# 多房间地图多随机种子并行测试（3 组独立隔离 ROS/Gazebo 端口并发）
python3 run_multi_room_benchmark.py \
  --scenes office willowgarage_west willowgarage_east ward_clinic turtlebot3_house robocup_indoor \
  --seeds 0 1 2 --modes refined --workers 3

# 一键渲染所有轨迹图、优化前后对比图、6 房间建筑全景画廊与 GIF 动画
python3 plot_gazebo_results.py
```
