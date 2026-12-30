# 零通信协同扩视场与窄门腾位控制设计方案（CBF-QP 版升级文档）

本文档针对当前一阶二维偏置点 CBF-QP 版本（`from_scratch/`）中**“后车过弯绕障或穿窄门掉队时，前车如何从被动减速等待升级为主动调整位置扩大净空、腾出运动空间”**的问题，给出完整物理诊断、闭式数学设计、理论兼容性分析与代码级改造方案。

**严格保持原有四大信息边界不变**：本方案不引入任何无线通信报文、不给跟随者提供全局地图、不预设几何编队槽位、不存储父子生成树指针，全部协同动作仅由每台小车现有的局部激光扫描圆盘 $\mathcal B_{R_s+r_{\mathrm{probe}}}(p_i)$ 与 URED 局部状态驱动。

---

## 一、现状诊断：现有 CBF 版本做了什么，还缺什么？

### 1.1 零通信下“谁在管后车”的几何机制
在现有 `src/connectivity_retrieval_sim.py` 中，跟随者之间虽无父子身份指针，但距离与视线（LOS）具有天然几何对称性：只要后车 $j$ 与前车 $i$ 之间不存在更低应力的第三台两跳见证车 $m$，不仅后车算出 $w_{ji}=1$，前车在本地独立算出的有向权重同样满足 $w_{ij}=1$。因此每一条关键单桥天然处于**双端互锁**状态。

### 1.2 现有控制器的能力边界与三大物理痛点

| 角色 / 层级 | 现有版本已具备的行为 | 现有版本的物理痛点（待解决） |
|---|---|---|
| **领导者 $0$** (`L1077-L1154`) | 转向死锁于离线中轴线 $\omega_0=\omega_{\mathrm{path}}$；当身后保留边接近距离或视线极限时，一维切向 CBF 压低线速度 $v_0^*\to 0$ | **痛点 1（车头只刹停、不借外道扩角）**：刚拐过 $90^\circ$ 门框或走廊弯角时只会原地刹停，不会利用走廊外侧富余宽度主动外摆来敞开门内透视张角 |
| **跟随者标称层** (`L769-L873`) | 双向凝聚回拉 + 门框可见性枢轴 $p_{ij}^{\mathrm{vis}}$ + 靠近领导者时的切向滑移（$0.40\,n_{\mathrm{tan}}$） | **痛点 2（窄门出口“堵门效应”）**：前车刚出 $0.52\text{--}0.70\,\mathrm{m}$ 窄门后因等后车而减速停在门口正前方，其机间防撞屏障 $h_{ji}^{\mathrm{col}}$ 像一堵软墙反过来封堵后车出路 |
| **跟随者 CBF-QP 层** (`L685-L766`) | 视线净空跌破激活阈值（$0.24\,\mathrm{m}$）后，负梯度 $-\nabla_{q_i}\tilde c$ 会被动将前车往墙角外法向推开 | **痛点 3（双端对称缓冲导致门内车三重夹击）**：门外宽阔处前车与门内狭窄处后车使用相同视线缓冲 $\delta_\ell$，门内后车同时受左右门框 $h^{\mathrm{obs}}$ 与视线 $h^\ell$ 夹击，造成办公楼场景 `13.96%` 的步数触发软松弛 |

---

## 二、核心思想：基于“局部空间宽窄差”的无通信角色涌现

机器人 $i$ 在本地扫描半径 $R_s+r_{\mathrm{probe}}$ 内已经同时测出了自身到最近障碍物的距离 $d_{\mathrm{obs}}(p_i)$ 与可见同伴估计位置到障碍物的距离 $d_{\mathrm{obs}}(\widehat p_j^{(i)})$（见现有代码 `L800-L825`）。定义无状态**局部空间宽窄非对称度（Local Clearance Asymmetry）**：

\[
\Delta d_{ij}^{\mathrm{clear}} = d_{\mathrm{obs}}(p_i) - d_{\mathrm{obs}}\bigl(\widehat p_j^{(i)}\bigr).
\]

- 当 $\Delta d_{ij}^{\mathrm{clear}} > 0$ 时：**机器人 $i$ 已经处在门外或路口开阔区，而同伴 $j$ 正卡在门框内或窄道瓶颈处**；
- 无需任何通信协商，**处在宽阔处（活动自由度大）的机器人 $i$ 自动承担“主动外摆扩视场 + 腾空窄门出口 + 提前介入护边 CBF”的协同责任**，为卡在窄处的同伴 $j$ 创造最宽松的通行环境。

---

## 三、三项具体公式改造方案

### 3.1 改造 1：跟随者标称层 —— 拐角预扩视场与窄门出口腾位

在原标称速度式 (14) 基础上，叠加两项光滑有界的局部协同速度 $u_i^{\mathrm{coop}} = \frac{1}{\bar d_i}\sum_{j\in\mathcal N_i^a}\tilde w_{ij}(u_{ij}^{\mathrm{widen}} + u_{ij}^{\mathrm{clear}})$：

1. **拐角主动预扩视场项 $u_{ij}^{\mathrm{widen}}$（单向宽处激活，提前拐大弯充当“外圈灯塔”）**：
\[
\begin{aligned}
\sigma_{ij}^{\mathrm{wide}} &= S\!\left(\frac{\Delta d_{ij}^{\mathrm{clear}} - 0.04}{\Delta d_{\mathrm{ref}}}\right) S\!\left(\frac{d_{\mathrm{obs}}(p_i) - c_{\mathrm{free,min}}}{0.12}\right),\\
u_{ij}^{\mathrm{widen}} &= k_{\mathrm{wide}}\,S\!\left(\frac{c_{\mathrm{wide}}-\tilde c_{ij}}{\Delta c_{\mathrm{wide}}}\right)S\!\left(\frac{\Delta c_{ij}^{\mathrm{ncvx}}-\delta_{\mathrm{ncvx}}}{0.10}\right)S\!\left(\frac{R_{\mathrm{lim}}-d_{ij}}{0.25}\right)\sigma_{ij}^{\mathrm{wide}}\frac{\nabla_{p_i}\tilde c(p_i,\widehat p_j^{(i)})}{\|\nabla_{p_i}\tilde c(p_i,\widehat p_j^{(i)})\|_2 + \epsilon_g},
\end{aligned}
\]
其中 $\sigma_{ij}^{\mathrm{wide}} \in [0,1]$ 严格在 $\Delta d_{ij}^{\mathrm{clear}} > 0$（前车 $i$ 处宽阔空间、后车 $j$ 处狭窄空间）时单向激活，不干扰门内后车沿可见性枢轴 $p_{ji}^{\mathrm{vis}}$ 穿门；由于 $\nabla_{p_i}\tilde c$ 垂直于内侧墙角指向走廊外圈，过弯前车会自动放大转弯半径站到路口外侧。

2. **窄门出口斜前弧线腾位项 $u_{ij}^{\mathrm{clear}}$（$C^\infty$ 光滑消除前车堵门）**：
\[
\begin{aligned}
\beta_{ij}^{\mathrm{door}} &= S\!\left(\frac{c_{\mathrm{door}} - d_{\mathrm{obs}}(\widehat p_j^{(i)})}{0.10}\right)S\!\left(\frac{\Delta d_{ij}^{\mathrm{clear}} - \delta_{\mathrm{clr}}}{0.10}\right)S\!\left(\frac{d_{\mathrm{clr}} - d_{ij}}{0.22}\right)S\!\left(\frac{R_{\mathrm{lim}}-d_{ij}}{0.25}\right),\\
s_{ij}^{\mathrm{open}} &= \tanh\!\left(\frac{\nabla d_{\mathrm{obs}}(p_i)^{\mathsf T} n_{ij,\perp}^{\mathrm{out}} + \varepsilon_{\mathrm{chir}}}{\sigma_{\mathrm{open}}}\right), \qquad t_{ij}^{\mathrm{open}} = s_{ij}^{\mathrm{open}}\,n_{ij,\perp}^{\mathrm{out}},\\
u_{ij}^{\mathrm{clear}} &= k_{\mathrm{clr}}\,\beta_{ij}^{\mathrm{door}}\Bigl(\alpha_r\,n_{ij}^{\mathrm{out}} + \alpha_t\,t_{ij}^{\mathrm{open}}\Bigr),
\end{aligned}
\]
其中 $n_{ij}^{\mathrm{out}} = (p_i - \widehat p_j^{(i)})/d_{ij}$ 推动刚出窄门的前车继续往门外多走半米不停在门槛上，带微弱一致手性偏置 $\varepsilon_{\mathrm{chir}} = 0.04$ 的双曲正切 $s_{ij}^{\mathrm{open}} \in (-1,1)$ 消除对称门口中轴线上的 $\operatorname{sign}(0)$ 跳变并引导前车平滑斜移至走廊开阔侧以腾空出站通道。在开阔空间与终端回收区 $\mathcal R_{\mathrm{rec}}$ 内，两项均光滑归零。

### 3.2 改造 2：跟随者二维 CBF-QP 层 —— 活动空间加权的非对称护边缓冲

将机器人 $i$ 对保留边 $(i,j)$ 的视线净空屏障升级为空间宽窄自适应协同屏障：
\[
\begin{aligned}
\delta_{\ell,ij}^{\mathrm{eff}} &= \delta_\ell + \delta_{\mathrm{coop}}\,w_{ij}\,S\!\left(\frac{d_{\mathrm{obs}}(p_i) - d_{\mathrm{obs}}(\widehat p_j^{(i)})}{\Delta d_{\mathrm{ref}}}\right)S\!\left(\frac{d_{\mathrm{obs}}(p_i) - c_{\mathrm{free,min}}}{0.12}\right),\\
h_{ij}^{\ell,\mathrm{coop}}(q_i,p_j) &= \tilde c(q_i,p_j) - \bigl(c_{\min} + \delta_{\ell,ij}^{\mathrm{eff}} + 0.5\ell\bigr).
\end{aligned}
\]
门外宽处的 $i$ 会比门内窄处的 $j$ 提前 $\delta_{\mathrm{coop}}$ 触碰 CBF 边界并主动外摆维持 $\tilde c_{ij}$，使卡在窄门内的 $j$ 免受墙体与视线屏障的同时夹击。

### 3.3 改造 3：领导者 $0$ 控制层 —— 自适应走廊安全管道二维扩视场 CBF-QP

1. **自适应安全管道半径**：
\[
r_{\mathrm{tube}}(s_0) = \min\Bigl(\bar r_{\mathrm{tube}},\ \max\bigl(0,\ d_{\mathrm{obs}}(p_{\mathrm{path}}(s_0)) - r_{\mathrm{body}} - \delta_o - \ell - \delta_{\mathrm{tube}}\bigr)\Bigr).
\]
窄门处 $r_{\mathrm{tube}}\to 0$ 自动收紧居中；宽走廊拐角处 $r_{\mathrm{tube}}\approx 0.25\text{--}0.35\,\mathrm{m}$ 允许横向借道。

2. **过弯外摆目标点与二维管道 CBF-QP**：
\[
p_{0,\mathrm{aim}}^{\mathrm{wide}} = p_{\mathrm{aim}} + \operatorname{clip}_{\| \cdot \|_2 \le 0.85\,r_{\mathrm{tube}}(s_0)}\!\left(k_{0,\mathrm{wide}}\sum_{j\in\mathcal N_0^a} w_{0j}\,S\!\left(\frac{c_{\mathrm{wide}}-\tilde c_{0j}}{\Delta c_{\mathrm{wide}}}\right)\frac{\nabla_{p_0}\tilde c_{0j}}{\|\nabla_{p_0}\tilde c_{0j}\|_2 + \epsilon_g}\right),
\]
并在偏置点 $q_0=p_0+\ell t_0$ 上求解含管道屏障 $h_0^{\mathrm{tube}}(q_0)=r_{\mathrm{tube}}(s_0)^2-\|q_0-p_{\mathrm{path}}(s_0)\|_2^2\ge 0$、避障防撞屏障及见证松弛距离/视线屏障的二维 CBF-QP，实现“适度减速 + 借外道扩视场”的最优协同。

---

## 四、理论兼容性与已落地源码映射

- **引理 1–2 & 定理 1–3 完全兼容**：拓扑权重规则不变（定理 1 原样保留）；保留状态无关硬连通屏障 $h_{ij}^{\ell,\mathrm{hard}} \ge 0$（权重 $\rho_{\mathrm{conn}}=2500$）并叠加分层协同预扩屏障 $h_{ij}^{\ell,\mathrm{coop}}$（权重 $\rho_{\mathrm{wide}}=160$）及领导者统一二维偏置点走廊管道 CBF-QP（$h_0^{\mathrm{tube}}(q_0) = r_{\mathrm{tube}}^{\mathrm{cbf}}(s_\perp) - \|q_0 - p_{\mathrm{path}}(s_\perp)\|_2 \ge 0$，外摆偏移仅投影至路径法向 $n_{\mathrm{path}}^\perp(s_0)$ 且 $v_0 \in [0,\bar v_0]$），定理 2 正向不变性严格保真；协同项一致有界（定理 3 切换 ISS 收敛界不变）。
- **已同步升级源码位置**：
  1. 原版二维数值仿真器：`LOS_Connectivity_Retrieval_Complete_Package/from_scratch/src/connectivity_retrieval_sim.py`（`Config`、`solve_offset_unicycle_cbf_qp`、`build_local_cbf_constraints`、`compute_follower_nominal_transport`、`run_episode` 领导者二维管道 CBF-QP）。
  2. Gazebo 11 + ROS Noetic 刚体闭环控制器：`LOS_Connectivity_Retrieval_Complete_Package/gazebo_sim/theory_refined_controller.py`（`RefinedConfig`、`compute_smooth_follower_transport`、`build_refined_local_cbf_constraints`、`solve_leader_2d_tube_widening_cbf_qp`、`solve_metric_offset_unicycle_cbf_qp`）及 `gazebo_los_retrieval_node.py`。
