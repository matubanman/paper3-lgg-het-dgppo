# 基于见证松弛视线连通控制的无通信机会式多机器人回收

## 摘要

无线通信受限环境中的分散移动机器人机会式回收任务，要求单个领导者机器人巡逻未知或已知结构空间、在局部视线（Line-of-Sight, LOS）接触下激活处于等待状态的跟随者，并在仅依赖局部视线测量的条件下将不断增长的多跳机器人队列引导回指定回收区。现有连通保持控制器通常依赖无线图状态交换、预设几何编队、存储生成树父节点指针，或直接在差速驱动轮轴中心施加非完整一维速度投影，导致障碍物梯度与航向正交时出现人为奇异锁死。本文提出一种四模块纯传统闭环控制架构：仅允许领导者离线访问静态占据栅格地图规划巡逻与返航路径，而所有跟随者严格保持无地图、无无线通信、无预设编队且无父子生成树状态。第一，构建边局部噪声匹配半隐式一致鲁棒精确微分器（URED），仅由含噪距离-方位观测估计邻居相对速度，无需机间数据包传输；第二，提出尺度不变的无状态平滑 LoS-Gabriel（LGG）图重构机制，构造无量纲距离-遮挡综合边应力，并在局部认证两跳见证节点提供更低应力中继时平滑释放高应力对角弦；第三，设计非凸突出门控可见性枢轴（Visibility-Pivot）传输律，在无地图条件下引导跟随者绕过 $90^\circ$ 门框拐角，同时将平滑 LGG 权重嵌入见证松弛控制障碍函数（Witness-Relaxed CBFs）；第四，利用近恒等前视偏置点微分同胚映射将单轮车线速度与角速度映射为满秩二维平面控制向量，构建统一的二维凸控制障碍函数二次规划（2-D CBF-QP），并配合领导者路径锁定切向速度节拍控制。在显式假设 A1--A8 下，本文严格建立了物理 LOS 图与无状态平滑 LGG 子图的连通分量等价性、未松弛关键桥接边与物理安全裕度的正向不变性、有限时间机会式激活以及切换拉普拉斯公共 Lyapunov 输入状态稳定（ISS）实用回收收敛界。在开阔工作空间（$n=20$ 种子，6 个跟随者）、非凸障碍物压力场景（$n=20$ 种子，6 个跟随者）以及全尺寸 $30\,\mathrm{m}\times 22\,\mathrm{m}$ 多房间办公楼地图场景（$n=10$ 种子，7 个跟随者）上的差速驱动多随机种子仿真表明：完整控制器在全部 50 组主基准实验中均实现 100.0% 跟随者发现率、100.0% 返航阶段物理与平滑 LGG 连通保持率以及严格为正的墙体与机间安全净空（零碰撞），零松弛 2-D CBF-QP 可行率平均值分别为 100.0%、98.97% 与 86.04%；而去除安全实现层的纯传输对比基线在办公楼返航阶段的连通率跌至 0.0%。本文同时如实报告了适用假设边界、窄门通道条件可行性诊断与实机迁移局限。

## 关键词

无通信多机器人系统，视线连通性，无状态图重构，控制障碍函数，非完整移动机器人，机会式回收。

![所提四模块无通信机会式回收架构的闭环信息流。仅领导者 $0$ 离线读取静态地图；跟随者 $1,\dots,N_f$ 纯粹依赖局部含噪 LOS 感知、噪声匹配 URED 相对速度估计、无状态平滑 LoS-Gabriel（LGG）权重评估、可见性枢轴传输律以及见证松弛二维微分同胚偏置点 CBF-QP 实现安全控制。](results/connectivity_architecture.pdf){width=0.98\linewidth}

## 一、引言

地下巷道、室内建筑综合体及电磁受限区域中的多机器人搜索、巡检与资产回收任务，往往同时面临无线通信拒止与严重的信息不对称。单台具备较强任务能力的领导者机器人可以在出发前离线加载建筑平面栅格图以规划覆盖巡逻与返航路线，而散布在未知位置的待命或受困跟随者机器人既无无线收发设备，也不具备全局环境地图。在此类静默部署场景中，跟随者仅在无遮挡光学或测距-方位视线（LOS）射线导通时才能观测并响应邻近同伴。因此，多机器人回收任务的核心在于：随着待命同伴被逐一发现并穿越狭窄走廊与 $90^\circ$ 房门拐角，动态组装、重构并全程维持一条以领导者为根的多跳 LOS 连通网络。

在非凸室内环境中维持多跳 LOS 连通回收同时暴露出四个相互耦合的控制瓶颈，现有文献极少在同一闭环框架内加以解决：

1. *非凸拐角处的拓扑对角弦锁死：* 对所有初始活动边施加硬测距与可见性势场或障碍约束的连通控制器 [@l01; @l02; @l03; @l06; @l26; @liang2026visibility]，在队伍绕过柱体或房间隔墙时极易发生几何死锁。跨越墙角的直接视觉弦净空迅速恶化，即便中间中继机器人已围绕墙角建立起安全的两跳通路，硬约束仍会阻止该冗余弦释放。反之，离散生成树切换或移动接入点调度协议 [@l04; @l05; @l07; @l08] 依赖数据包握手、拓扑记忆与防环仲裁，无法在零通信条件下运行。
2. *传感器噪声下的无通信相对速度估计：* 二阶阻尼同步与障碍函数李导数均需要邻居相对速度，但通信静默禁止速度广播。经典滑模精确微分器 [@cruz2011uniform] 若未将符号正则化阈值与离散采样噪声基底匹配，会将测距-方位噪声放大为高频抖振。
3. *无地图跟随者的墙角吸引陷阱：* 标准拉普拉斯一致性沿欧氏直线弦牵引跟随者飞向可见邻居。在 $90^\circ$ 门框处，欧氏引力直接穿墙指向门后，导致无地图跟随者被钉死在墙角凹槽或在领导者身后停滞。
4. *非完整轮轴中心 CBF 航向奇异性：* 直接在差速驱动轮轴中心 $\dot p_i = v_i[\cos\theta_i,\sin\theta_i]^{\mathsf T}$ 上施加空间障碍函数导数，会将瞬时控制自由度坍缩至一维航向射线。一旦障碍物或视线净空梯度与当前航向 $\theta_i$ 近似正交，标量线速度系数 $(\nabla_{p_i} h)^{\mathsf T} t_i \to 0$，即便角速度转向 $\omega_i$ 可立即旋转车体脱离边界，一维二次规划也会触发人为不可行与急停。

本文在纯传统解析闭环控制框架（图 1）内统一攻克上述四项瓶颈，主回路无需任何无线通信、跟随者地图、预设几何编队偏置、父节点指针或强化学习策略。每个活动机器人通过噪声匹配半隐式 URED 观测器局部估计邻居相对运动，并在活动可见邻域上计算尺度不变的 $C^1$ 平滑 LoS-Gabriel（LGG）边权重。本文将连续 LGG 权重直接嵌入*见证松弛控制障碍函数（Witness-Relaxed CBFs）*：其松弛裕度 $M_a(1-w_{ij})$ 在未松弛关键桥接边（$w_{ij}=1$）上严格归零以锁定全局连通脊柱，而在局部认证两跳中继桥建立后（$w_{ij}\to 0$）平滑放开冗余对角弦。针对非凸室内差速驱动运动，设计突出门控可见性枢轴传输律引导跟随者绕过遮挡门框顶点，并引入近恒等前视偏置点微分同胚映射 $q_i = p_i + \ell t_i$（$\det M(\theta_i)=\ell>0$），在二维 $(v_i,\omega_i)$ 凸二次规划中同时实现壁面避障、机间避碰、测距保持与 $C^\infty$ 对数求和指数（LSE）视线净空约束。

本文的主要贡献包括四个方面：

1. *信息不对称无通信机会式 LOS 回收建模：* 在严格禁止跟随者访问地图与无线通信、无预设编队与生成树指针的约束下，形式化定义了多机器人视觉发现、多跳拐角传输与回收问题（第三节）。
2. *无状态平滑 LoS-Gabriel 重构与见证松弛 CBF 耦合机制：* 基于 $C^\infty$ LSE 平滑线段净空场构造尺度不变的 $C^1$ 两跳见证加权规则，并与见证松弛 CBF 及突出门控可见性枢轴传输律深度耦合，无需离散树切换即可消除拐角对角弦死锁（第四节与第五节 A--B）。
3. *满秩微分同胚二维 CBF-QP 与条件切换 ISS 理论：* 利用前视偏置点微分同胚映射与领导者路径锁定速度节拍消除一维轮轴中心航向奇异性，在显式假设 A1--A8 下严格证明了 1-Lipschitz 轮轴安全裕度传递、连通分量等价性、关键桥接边正向不变性、有限时间激活及公共 Lyapunov 切换拉普拉斯 ISS 收敛界（第五节 C--D、第六节与附录 A）。
4. *可复现多场景多随机种子实证审计：* 在开阔空间（$n=20$）、稀疏非凸障碍（$n=20$）及全尺寸 $30\,\mathrm{m}\times 22\,\mathrm{m}$ 办公楼地图（$n=10$）共 50 组主基准实验及噪声、规模、拓扑切换与边脱落消融实验中，完整报告分布统计、零碰撞安全净空及窄门条件 QP 可行性诊断（第七节与第八节）。

## 二、相关工作

### A. 代数连通度与图论连通保持控制

分布式连通保持控制已通过代数连通度（$\lambda_2$）梯度律 [@l01; @l21]、导航函数与势场障碍 [@l02; @l03; @l06; @l10]、间歇连通与移动接入点调度 [@l04; @l05]、事件触发无人艇编队 [@l08]、混合多任务图控制 [@l09]、导出子图完整性保持 [@l07] 以及不确定性感知分散保持 [@l23] 得到深入研究。然而，代数连通度幂迭代估计器与离散树切换方法通常需要多跳无线包交换，或强制锁定初始边集，在非凸隔墙遮挡直接弦时易引发严重过约束。

### B. 视线可见性与中继部署网络

面向障碍遮挡的视线连通研究涵盖实时 LOS 中继部署（RELINK）[@l20]、LOS 双连通控制 [@l22]、远征中继链（CARA）[@l24]、同步部署与跟踪 [@l25]、自适应领航-跟随避障 [@l26]、网络化编队避障 [@l27] 以及领导者引导刚性可见性编队 [@liang2026visibility]。但现有可见性控制器要么强制维持刚性几何编队 [@l26; @l27; @liang2026visibility]（无法收缩变形以单列穿过 $0.52\text{--}0.70\,\mathrm{m}$ 窄门），要么依赖共享占据栅格图与显式中继角色分配 [@l20; @l24]。

\begin{table*}[!t]
\centering
\caption{代表性多机器人连通保持与视线控制范式的结构特性对比}
\label{tab:zh_literature}
\footnotesize
\setlength{\tabcolsep}{4.8pt}
\begin{tabular}{@{}lcccccc@{}}
\toprule
控制范式 / 代表文献 & 无无线通信 & 跟随者无地图 & 无预设编队 & 无生成树指针 & LOS 遮挡感知 & 满秩非完整 QP \\
\midrule
代数连通度 / 势场保持 \cite{l01,l02,l03,l06,l21} & 否 & 是 & 部分 & 是 & 否 & 否 \\
生成树 / 间歇连通调度 \cite{l04,l05,l07,l08} & 否 & 部分 & 是 & 否 & 否 & 否 \\
有地图 LOS 中继部署 \cite{l20,l22,l24,l25} & 否 & 否 & 是 & 否 & 是 & 否 \\
刚性可见性编队 + URED \cite{l26,l27,liang2026visibility} & 是 & 是 & 否 & 否 & 是 & 否 \\
反应式 / CBF 分散避碰 \cite{l11,l14,l18,l28,l29,l30} & 部分 & 是 & 是 & 是 & 否 & 部分 \\
\textbf{本文四模块控制架构} & \textbf{是} & \textbf{是} & \textbf{是} & \textbf{是} & \textbf{是（$C^\infty$ LSE）} & \textbf{是（$\det M=\ell>0$）} \\
\bottomrule
\end{tabular}
\end{table*}

### C. 无通信相对感知与非完整避碰

仅利用局部相对测量的分散式导航包括互惠朝向与反应式避碰 [@l11; @l12; @l13; @l16; @l17]、不确定性缓冲 Voronoi 单元 [@l14]、学习型稀疏通信避碰 [@l15]、非完整无死锁避碰（MCCA）[@l18] 及信念空间协同规划 [@l19]。此类纯排斥或 Voronoi 方法虽能实现局部防撞，但无法维持连接探索领导者的全局多跳 LOS 链。针对未知邻居速度估计，Cruz-Zavala 等 [@cruz2011uniform] 提出一致鲁棒精确微分器（URED），并被近期可见性刚性编队 [@liang2026visibility] 采用；本文进一步构造了面向离散采样与间歇激活 LOS 边的噪声匹配半隐式 URED。

### D. 控制障碍函数与安全约束实现

分布式与非光滑 CBF 框架 [@l28; @l29; @l30; @l31] 通过凸二次规划合成最小侵入安全滤波器；安全强化学习方法则将学习策略与鲁棒、神经或扰动观测器 CBF 相结合 [@l32; @l33; @l34; @l35; @l36; @l37]。本文不依赖难以在未知建筑平面上进行解析稳定性认证的黑盒策略，而是保持闭环完全解析与传统控制化，直接在几何 CBF-QP 结构内部解决拓扑弦释放与非完整满秩可实现性（表 I）。

![非凸障碍物场景（Seed 0）中物理 LOS 弦（灰色虚线）与保留平滑 LoS-Gabriel 中继边（绿色实线）的四阶段演化。跨越障碍物拐角的高应力对角弦在两跳拐角中继建立更低应力桥梁后被平滑释放。](results/connectivity_topology_snapshots.pdf){width=0.98\linewidth}

## 三、系统模型与问题定义

### A. 差速驱动运动学与非对称信息边界

考虑由 1 台领导者（$i=0$）与 $N_f<\infty$ 台初始静止跟随者组成的有限机器人集合 $\mathcal V=\{0,1,\dots,N_f\}$，运行于包含静态闭合障碍物 $\mathcal O\subset\mathcal W$ 的二维工作空间 $\mathcal W\subset\mathbb R^2$。每台机器人为物理半径 $r_{\mathrm{body}}>0$ 的圆形差速驱动车辆，轮轴中心位置 $p_i=[x_i,y_i]^{\mathsf T}\in\mathbb R^2$，航向角 $\theta_i\in\mathbb S^1$，线速度 $v_i$，角速度 $\omega_i$：
\[
\begin{aligned}
\dot p_i &= v_i t_i(\theta_i) + d_{p,i}(t), \qquad \dot\theta_i = \omega_i,\\
t_i(\theta_i) &= [\cos\theta_i,\sin\theta_i]^{\mathsf T}, \qquad n_i(\theta_i) = [-\sin\theta_i,\cos\theta_i]^{\mathsf T},
\end{aligned}
\tag{1}
\]
满足执行器盒式约束 $v_i\in[v_{\min},v_{\max}]$（$v_{\min}<0<v_{\max}$）、$|\omega_i|\le\omega_{\max}$ 及有界平面扰动 $\|d_{p,i}(t)\|_2\le\bar d_p$。左右轮角速度由车轮半径 $r_w$ 与轮距 $b$ 唯一确定：$\omega_{R,i}=(2v_i+b\omega_i)/(2r_w)$，$\omega_{L,i}=(2v_i-b\omega_i)/(2r_w)$。

**非对称地图与零通信边界：** 机器人间不存在无线信道，禁止广播位姿、速度、边权重或树指针。领导者 $0$ 可在出发前离线读取静态占据栅格图，规划满足避障裕度的巡逻折线 $\Gamma_c$ 与终点位于回收区 $\mathcal R_{\mathrm{rec}}$ 内的返航折线 $\Gamma_r$。跟随者 $1,\dots,N_f$ 完全无地图且不知晓 $(\Gamma_c,\Gamma_r)$，仅依赖自身里程计、半径 $R_s+r_{\mathrm{probe}}$ 内的局部障碍物测距扫描以及对可见同伴的含噪相对 LOS 观测。

### B. $C^\infty$ 平滑线段净空场与物理 LOS 图

记 $d_{\mathrm{obs}}(x)$ 为点 $x$ 到障碍物边界 $\partial\mathcal O$ 的符号欧氏距离。为避免原始射线最小值 $\min_{\tau\in[0,1]} d_{\mathrm{obs}}((1-\tau)a+\tau b)$ 在多拐角竞争时的不可微性，并防止稀疏采样穿透 $0.15\,\mathrm{m}$ 薄隔墙，机器人 $i$ 在其局部扫描圆盘 $\mathcal B_{R_s+r_{\mathrm{probe}}}(p_i)$ 内对线段 $(a,b)$ 取 $K_c=\max(16,\lceil\|b-a\|_2/\Delta s\rceil)$ 个内部采样点 $s_k=(1-\tau_k)a+\tau_k b$（$\tau_k=\frac{k}{K_c+1}$，$\Delta s=0.04\,\mathrm{m}$），构造 $C^\infty$ 对数求和指数（LSE）光滑下界：
\[
\tilde c(a,b) = -\frac{1}{\beta_c}\ln\sum_{k=1}^{K_c}\exp\bigl(-\beta_c\,d_{\mathrm{obs}}(s_k)\bigr)
\le \min_{1\le k\le K_c} d_{\mathrm{obs}}(s_k),
\tag{2}
\]
设软最小权重 $\sigma_k=\exp(-\beta_c d_{\mathrm{obs}}(s_k))/\sum_{r=1}^{K_c}\exp(-\beta_c d_{\mathrm{obs}}(s_r))$，则两端点解析雅可比严格为局部障碍法向的同号凸组合：
\[
\nabla_a\tilde c(a,b)=\sum_{k=1}^{K_c}\sigma_k(1-\tau_k)\nabla d_{\mathrm{obs}}(s_k),\quad
\nabla_b\tilde c(a,b)=\sum_{k=1}^{K_c}\sigma_k\tau_k\nabla d_{\mathrm{obs}}(s_k),
\tag{3}
\]
并同步给出软最近遮挡点 $q^c(a,b)=\sum_k\sigma_k s_k$ 及指向自由空间的单位法向量 $n^c(a,b)$。

记 $t$ 时刻活动节点集合为 $\mathcal V_a(t)\subseteq\mathcal V$（初值 $\mathcal V_a(0)=\{0\}$）。认证物理 LOS 图定义为 $G_{\mathrm{LOS}}(t)=(\mathcal V_a(t),\mathcal E_{\mathrm{LOS}}(t))$，其中 $(i,j)\in\mathcal E_{\mathrm{LOS}}(t)$ 当且仅当 $d_{ij}(t)=\|p_i-p_j\|_2\le R_s-\delta_r$ 且 $c_{ij}^{\mathrm{phys}}(t)\ge c_{\min}+\delta_\ell$。等待跟随者 $q\notin\mathcal V_a(t)$ 在一个采样周期 $\Delta t$ 内通过认证 LOS 边观测到任一活动节点后即不可逆地切换为 `ACTIVE`。

### C. 控制目标与显式理论假设

理论分析建立在以下八项显式充分条件之上：**A1（参考轨迹光滑性与速度裕度）** $(\Gamma_c,\Gamma_r)$ 分段 $C^2$ 且领导者标称速度 $\bar v_0\le\eta_v v_{\max}$（$\eta_v\in(0,1)$）；**A2（非对称地图可行性）** 领导者路线保持壁面净空 $\ge r_{\mathrm{body}}+\delta_o$，跟随者无地图无通信；**A3（有界感知与观测残差）** 测距、净空及障碍导数误差一致有界，相对加速度 $\|a_{ij}\|\le L$ 使噪声正则化半隐式 URED 误差一致最终有界 $(\bar e_r,\bar e_s,\bar\sigma_s)$；**A4（带缓冲发现集被扫过）** 每个可发现跟随者的 $\ell$-缓冲可见域 $\mathcal D_q$ 至少被活动节点驻留 $\ge\Delta t$；**A5（二维偏置点 QP 零松弛可行性）** 在主张严格正向不变性的区间上 2-D CBF-QP 存在零松弛解 $\varepsilon_i=0$ 且障碍物在制动边界前进入探测半径；**A6（非 Zeno 切换与一致牵引谱）** $k_p>0,k_v\ge 0,\beta_0\ge 1$，对称化跟随者牵引拉普拉斯矩阵满足 $0<\underline\lambda I\preceq H(t)\preceq\overline\lambda I$；**A7（局部两跳见证几何认证裕度）** 候选桥 $(m,j)$ 满足 $\delta_r^{\mathrm{wit}}\ge 2\bar e_r,\ \delta_\ell^{\mathrm{wit}}\ge 2\bar e_c,\ \delta_s>2\bar\sigma_s+\kappa^{-1}\ln 2$；**A8（有向权重非对称小增益条件）** $\Delta H=\widehat H-H$ 满足 $\|\Delta H\|_2\le\bar\ell$，$r=k_v\|M^{-1}\|_2\bar\ell<1$ 且 $k_p\chi_{\bar\ell}\bar\ell < k_p\underline\lambda/(1+k_v\overline\lambda)$。

## 四、噪声匹配局部 URED 观测器与无状态平滑 LoS-Gabriel 图重构

### A. 模块一：边局部噪声匹配半隐式 URED 微分器

对每个可见邻居 $j\in\mathcal N_i(t)$，机器人 $i$ 维护局部状态 $(\widehat r_{ij},\widehat s_{ij})$ 估计相对位置 $r_{ij}=p_j-p_i$ 与相对速度 $s_{ij}^{\mathrm{vel}}=\dot p_j-\dot p_i$。记新息 $\tilde e_{ij}=\widehat r_{ij}-\check r_{ij}$，结合噪声匹配正则化参数 $\epsilon_{\mathrm{reg}}>3\sigma_m$ 按分量（$\alpha\in\{x,y\}$）定义 [@cruz2011uniform]：
\[
\begin{aligned}
\Phi_1(z_\alpha) &= \bigl(|z_\alpha|^{1/2}+\mu|z_\alpha|^{3/2}\bigr)\frac{z_\alpha}{\sqrt{z_\alpha^2+\epsilon_{\mathrm{reg}}^2}},\\
\Phi_2(z_\alpha) &= \left(\frac12 + 2\mu|z_\alpha| + \frac32\mu^2 z_\alpha^2\right)\frac{z_\alpha}{\sqrt{z_\alpha^2+\epsilon_{\mathrm{reg}}^2}},
\end{aligned}
\tag{4}
\]
并采用带物理速度饱和上界 $\bar s_{\max}=2v_{\max}+0.25$ 的半隐式辛欧拉更新：$\widehat s_{ij}^{\,-}=\operatorname{sat}_{\bar s_{\max}}(\widehat s_{ij}(t_k)-\Delta t\,k_{d2}\Phi_2(\tilde e_{ij}(t_k)))$，$\widehat r_{ij}(t_{k+1})=\widehat r_{ij}(t_k)+\Delta t(-k_{d1}\Phi_1(\tilde e_{ij}(t_k))+\widehat s_{ij}^{\,-})$。

### B. 模块二：尺度不变无状态平滑 LoS-Gabriel 重构

以有效感知半径 $R_{\mathrm{ref}}=R_s-\delta_r$ 归一化距离，在**已激活可见邻居集** $\mathcal N_i^a(t)$ 上定义无量纲距离-遮挡边应力：
\[
s_{ij} = \operatorname{smax}_\kappa\!\left(
\frac{\widehat d_{ij}}{R_{\mathrm{ref}}},
\frac{[c_{\mathrm{ref}}-\widehat c_{ij}]_+}{c_{\mathrm{ref}}-c_{\min}}
\right) + \eta_s\frac{\widehat d_{ij}}{R_{\mathrm{ref}}},
\tag{5}
\]
其中 $\operatorname{smax}_\kappa(a,b)=\kappa^{-1}\ln(e^{\kappa a}+e^{\kappa b})$。对任一候选活动见证节点 $m\in\mathcal N_i^a(t)\setminus\{j\}$，机器人 $i$ 在自身扫描圆盘内检验两跳桥 $(\widehat p_m^{(i)},\widehat p_j^{(i)})$ 的认证裕度并计算桥应力 $s_{imj}^{\mathrm{br}}=\operatorname{smax}_\kappa(s_{im},s_{mj}^{(i)})$。利用三次 Hermite 平滑阶跃 $S(z)=z_c^2(3-2z_c)$（$z_c=\operatorname{clip}_{[0,1]}(z)$），无状态有向权重为
\[
\begin{aligned}
\phi_{ijm} &= S\!\left(\frac{s_{ij}-s_{imj}^{\mathrm{br}}-\delta_s}{\tau_s}\right)
S\!\left(\frac{s_{\mathrm{safe}}-s_{imj}^{\mathrm{br}}}{\tau_s}\right),\\
w_{ij} &= \chi_{ij}\prod_{m\in\mathcal N_i^a(t)\setminus\{j\}}\bigl(1-\phi_{ijm}\bigr).
\end{aligned}
\tag{6}
\]
由于最小应力邻居 $j^\star\in\arg\min_{j\in\mathcal N_i^a} s_{ij}$ 自然满足 $s_{imj^\star}^{\mathrm{br}}\ge s_{im}\ge s_{ij^\star}$，故对一切 $m$ 恒有 $\phi_{ij^\star m}=0$，$w_{ij^\star}=\chi_{ij^\star}=1$ 连续成立，无需不连续的 `argmin` 硬覆盖分支。

## 五、可见性枢轴传输与见证松弛微分同胚 CBF-QP

### A. 模块三：非凸突出门控可见性枢轴标称传输

为区分“真正嵌入连线内部的非凸门框拐角”与“沿平直走廊并行的两台机器人”，定义非凸突出深度 $\Delta c_{ij}^{\mathrm{ncvx}}=\min(d_{\mathrm{obs}}(p_i),d_{\mathrm{obs}}(p_j))-\widehat c_{ij}$。仅当 $\widehat c_{ij}<c_{\mathrm{piv}}$ 且 $\Delta c_{ij}^{\mathrm{ncvx}}>\delta_{\mathrm{ncvx}}$ 时激活门框绕行枢轴点 $p_{ij}^{\mathrm{vis}}=q_{ij}^c+r_{\mathrm{piv}}n_{ij}^c+r_{\mathrm{tan}}t_{ij}^c$，其中 $t_{ij}^c$ 为从 $p_i$ 指向 $\widehat p_j^{(i)}$ 的定向壁面切向量，平滑插值目标为 $p_{ij}^{\mathrm{tar}}=(1-\alpha_{ij}^{\mathrm{piv}})\widehat p_j^{(i)}+\alpha_{ij}^{\mathrm{piv}}p_{ij}^{\mathrm{vis}}$。结合领导者牵引倍增系数 $\beta_0\ge 1$、度归一化 $\bar d_i=\max(1,\sum_{j\in\mathcal N_i^a}\tilde w_{ij})$、自由凝聚死区 $\psi_{\mathrm{free}}$ 与近距排斥项 $u_i^{\mathrm{sep}}$，跟随者无地图标称平面速度为：
\[
u_i^{\mathrm{nom}} = \frac{1}{\bar d_i}\sum_{j\in\mathcal N_i^a}\tilde w_{ij}\Bigl(
k_p\psi_{\mathrm{free}}\bigl(p_{ij}^{\mathrm{tar}}-p_i\bigr)
+ k_v\bigl(\widehat v_j^{(i)}-\nu_i\bigr)
\Bigr) + u_i^{\mathrm{sep}}.
\tag{7}
\]

### B. 见证松弛控制障碍函数与二维前视偏置点 CBF-QP（模块四）

我们将平滑 LGG 权重嵌入见证松弛 CBF：$\dot{\widehat h}_{ij}^a+\gamma_a\widehat h_{ij}^a\ge\delta_{\mathrm{rob}}^a-M_a(1-w_{ij})$（$a\in\{r,\ell\}$）。当 $(i,j)$ 为未松弛关键桥（$w_{ij}=1$）时松弛项归零以严格锁定连通；当两跳见证中继建立（$w_{ij}\to 0$）时平滑放开至 $-M_a$ 以无死锁释放冗余对角弦。

为彻底消除轮轴中心一维航向奇异性，在车体前方小偏置 $\ell=0.07\,\mathrm{m}$ 处定义前视控制点 $q_i=p_i+\ell t_i(\theta_i)$，其速度满足：
\[
\begin{aligned}
\dot q_i &= v_i t_i(\theta_i)+\ell\omega_i n_i(\theta_i) = M(\theta_i)[v_i,\omega_i]^{\mathsf T} =: \mu_i,\\
\det M(\theta_i) &= \ell > 0.
\end{aligned}
\tag{8}
\]
在 $q_i$ 处构造带显式 $\ell$-Lipschitz 缓冲的四类障碍函数：$h_i^{\mathrm{obs}}(q_i)=d_{\mathrm{obs}}(q_i)-(r_{\mathrm{body}}+\delta_o+\ell)$，$h_{ik}^{\mathrm{col}}(q_i,p_k)=\|q_i-p_k\|_2-(2r_{\mathrm{body}}+\delta_c+\ell)$，$h_{ij}^r(q_i,p_j)=(R_s-\delta_r-\ell)-\|q_i-p_j\|_2$，$h_{ij}^\ell(q_i,p_j)=\tilde c(q_i,p_j)-(c_{\min}+\delta_\ell+\ell)$，并求解关于 $(v_i,\omega_i)$ 的二维盒约束严格凸二次规划：
\[
\begin{aligned}
\min_{v_i,\omega_i,\varepsilon_i}\quad & \frac12\bigl\|M(\theta_i)[v_i,\omega_i]^{\mathsf T}-\mu_i^{\mathrm{nom}}\bigr\|_2^2 + \frac12\rho_\varepsilon\|\varepsilon_i\|_2^2\\
\text{s.t.}\quad
& \dot{\widehat h}_i^{\mathrm{obs}} \ge -\gamma_o h_i^{\mathrm{obs}}-\varepsilon_i^{\mathrm{obs}},\quad
\dot{\widehat h}_{ik}^{\mathrm{col}} \ge -\gamma_c h_{ik}^{\mathrm{col}}-\varepsilon_{ik}^{\mathrm{col}},\\
& \dot{\widehat h}_{ij}^a \ge -\gamma_a h_{ij}^a - M_a(1-w_{ij}) - \varepsilon_{ij}^a,\quad a\in\{r,\ell\},\\
& v_i\in[v_{\min},v_{\max}],\qquad |\omega_i|\le\omega_{\max}.
\end{aligned}
\tag{9}
\]
同时，领导者采用路径锁定航向跟踪（$\omega_0=\omega_{\mathrm{path}}$）与面向后方关键邻居的一维切向 CBF 速度节拍 $v_0^*\in[0,v_{0,\mathrm{nom}}]$，并在有地图室内建筑中按*净空单调瓶颈优先*顺序（先清扫 $0.52\text{--}0.70\,\mathrm{m}$ 窄翼，后清扫宽阔大厅）离线生成分离式巡逻路线 $\Gamma_c$ 与返航路线 $\Gamma_r$。

## 六、理论分析

在显式假设 A1--A8 下，闭环系统具备以下核心理论性质（完整逐步推导见附录 A 与配套中文证明档案）：

- **引理 1（无状态最小应力活动边保留）：** 对任意 $\mathcal N_i^a(t)\neq\emptyset$ 的活动机器人 $i$，局部最小应力邻居 $j^\star$ 恒满足 $\phi_{ij^\star m}=0$，从而 $w_{ij^\star}=\chi_{ij^\star}=1$ 在认证内部连续成立。
- **定理 1（连通分量等价性）：** 在 A3 与 A7 下，双端未完全松弛核心图 $G_{\mathrm{core}}(t)$、平滑重构图 $G_{\mathrm{LGG}}(t)$ 与物理视线图 $G_{\mathrm{LOS}}(t)$ 具有完全相同的连通分量：$\operatorname{Comp}(G_{\mathrm{core}}(t))=\operatorname{Comp}(G_{\mathrm{LGG}}(t))=\operatorname{Comp}(G_{\mathrm{LOS}}(t))$。
- **引理 2（微分同胚满秩控制与 1-Lipschitz 裕度传递）：** $\det M(\theta_i)=\ell>0$ 对一切航向成立；且 $q_i$ 处带 $\ell$ 缓冲障碍函数非负直接保证轮轴中心 $p_i$ 的真实物理避障、机间避碰、测距与视线净空裕度。
- **定理 2（见证松弛 CBF 下的全局视线连通与物理防撞）：** 在 A1--A7 下，活动机器人全程保持无碰撞，未松弛关键桥（$w_{ij}=w_{ji}=1$）严格正向不变，冗余弦仅在更低应力两跳桥已导通时释放，所有可发现等待跟随者在单采样周期内激活接入，$G_{\mathrm{LOS}}(t)$ 与 $G_{\mathrm{LGG}}(t)$ 全程保持领导者全局连通。
- **定理 3（切换拉普拉斯公共 Lyapunov ISS 与实用回收收敛）：** 在 A6 与 A8 下，选取无需对权重求导的公共欧氏 Lyapunov 函数 $V(e)=\frac12\|e\|_2^2$，获得正收缩率 $a_\Delta=\frac{k_p\underline\lambda}{1+k_v\overline\lambda}-k_p\chi_{\bar\ell}\bar\ell>0$ 及分段一致 ISS 上界：
  \[
  \|e(t)\|_2 \le e^{-a_\Delta(t-t_k)/2}\|e(t_k)\|_2
  + \frac{2b_\Delta}{a_\Delta}\sup_{\tau\in[t_k,t]}\Bigl(\sqrt{n_a}\,\|\nu_0(\tau)\|_2+\|\eta(\tau)\|_2\Bigr),
  \tag{10}
  \]
  当领导者停驻于回收区 $p_0^\star\in\mathcal R_{\mathrm{rec}}$（$\nu_0\equiv 0$）后，所有已激活跟随者指数收敛至紧致邻域 $\limsup_{t\to\infty}\|e(t)\|_2\le \frac{2b_\Delta}{a_\Delta}\bar\eta$。

## 七、实验协议

所有实验均在确定性差速驱动仿真器上使用独立随机种子执行。全场景统一固定物理与控制器参数：$r_{\mathrm{body}}=0.10\,\mathrm{m}$，$r_w=0.05\,\mathrm{m}$，$b=0.22\,\mathrm{m}$，$\ell=0.07\,\mathrm{m}$，$\omega_{\max}=2.20\,\mathrm{rad/s}$，$v_{\min}=-0.18\,\mathrm{m/s}$，$\delta_r=0.14\,\mathrm{m}$，$c_{\min}=0.080\,\mathrm{m}$，$\delta_\ell=0.025\,\mathrm{m}$，$\delta_o=\delta_c=0.040\,\mathrm{m}$（认证中心距墙阈值 $0.140\,\mathrm{m}$），$\beta_c=22.0\,\mathrm{m}^{-1}$，URED 参数 $(k_{d1},k_{d2},\mu,\epsilon_{\mathrm{reg}})=(2.6,2.4,0.15,0.022\,\mathrm{m})$（基准测量噪声 $\sigma_m=0.004\,\mathrm{m}$），平滑 LGG 参数 $(c_{\mathrm{ref}},\kappa,\eta_s,\delta_s,\tau_s,s_{\mathrm{safe}})=(0.21\,\mathrm{m},10.0,0.06,0.045,0.040,1.35)$，可见性枢轴参数 $(k_p,k_v,\beta_0,d_{\mathrm{free}},c_{\mathrm{piv}},\delta_{\mathrm{ncvx}},r_{\mathrm{piv}},r_{\mathrm{tan}})=(1.20,0.42,2.0,0.38\,\mathrm{m},0.24\,\mathrm{m},0.06\,\mathrm{m},0.25\,\mathrm{m},0.22\,\mathrm{m})$，CBF-QP 参数 $(\gamma_r,\gamma_\ell,\gamma_o,\gamma_c,M_r,M_\ell,\rho_\varepsilon)=(1.8,2.6,2.8,2.8,1.60,1.10,260.0)$。评估涵盖开阔场景（$n=20$ 种子/控制器，$N_f=6$，$R_s=1.95\,\mathrm{m}$，$T=90\,\mathrm{s}$）、稀疏非凸障碍场景（$n=20$ 种子，$N_f=6$）、全尺寸 $30\,\mathrm{m}\times 22\,\mathrm{m}$ Gazebo 办公楼占据栅格地图场景（$n=10$ 种子/控制器，$N_f=7$，$R_s=2.80\,\mathrm{m}$，含 $0.52\text{--}0.70\,\mathrm{m}$ 单列窄门，$255\,\mathrm{s}$ 巡逻 + $145\,\mathrm{s}$ 返航驻留，$T=400\,\mathrm{s}$），以及噪声扫描、规模扩展、平滑/硬阈值 LGG 切换消融与 5 秒外源冗余边脱落测试。

\begin{table*}[!t]
\centering
\caption{多场景机会式回收主基准实验汇总（独立随机种子上的样本均值 $\pm$ 标准差 [最小值, 最大值]）}
\label{tab:zh_benchmarks}
\footnotesize
\setlength{\tabcolsep}{4.0pt}
\begin{tabular}{@{}llcccccc@{}}
\toprule
实验场景 ($n$, $N_f$) & 控制器 & 全部发现率 & 返航物理连通 (\%) & 最小墙体净空 $h_{\min}^{\mathrm{obs}}$ (m) & 最小机间净空 $h_{\min}^{\mathrm{col}}$ (m) & 零松弛 QP (\%) & 终端回收半径 (m) \\
\midrule
开阔区域 ($n=20$, $6$) & 本文完整控制器 & $20/20$ ($6/6$) & $\mathbf{100.0 \pm 0.0}$ & 无障碍 & $\mathbf{+0.1715 \pm 0.0053}$ & $\mathbf{100.00 \pm 0.00}$ & $\mathbf{3.819 \pm 0.137}$ \\
 & & & $[100.0, 100.0]$ & & $[+0.1549, +0.1772]$ & $[100.00, 100.00]$ & $[3.616, 4.082]$ \\
开阔区域 ($n=20$, $6$) & 纯传输基线 & $20/20$ ($6/6$) & $100.0 \pm 0.0$ & 无障碍 & $+0.1185 \pm 0.0032$ & 无约束 & $4.254 \pm 0.147$ \\
 & & & $[100.0, 100.0]$ & & $[+0.1120, +0.1225]$ & & $[4.135, 4.596]$ \\
\midrule
非凸障碍压力场景 & 本文完整控制器 & $20/20$ ($6/6$) & $\mathbf{100.0 \pm 0.0}$ & $\mathbf{+0.0631 \pm 0.0021}$ & $\mathbf{+0.1401 \pm 0.0422}$ & $\mathbf{98.97 \pm 0.35}$ & $\mathbf{4.095 \pm 0.131}$ \\
($n=20$, $6$) & & & $[100.0, 100.0]$ & $[+0.0608, +0.0670]$ & $[+0.0781, +0.1794]$ & $[98.11, 99.56]$ & $[3.844, 4.298]$ \\
\midrule
全尺寸办公楼地图 & 本文完整控制器 & $\mathbf{10/10}$ ($7/7$) & $\mathbf{100.0 \pm 0.0}$ & $\mathbf{+0.0496 \pm 0.0195}$ & $\mathbf{+0.0507 \pm 0.0179}$ & $\mathbf{86.04 \pm 1.63}$ & $\mathbf{4.767 \pm 0.828}$ \\
($n=10$, $7$, $30\times 22\,\mathrm{m}$) & & & $[100.0, 100.0]$ & $[+0.0084, +0.0605]$ & $[+0.0264, +0.0854]$ & $[82.18, 87.79]$ & $[3.708, 6.543]$ \\
全尺寸办公楼地图 & 纯传输基线 & $10/10$ ($7/7$) & $0.0 \pm 0.0$ & $-0.0842 \pm 0.0132$ & $-0.1981 \pm 0.0604$ & 无约束 & $23.495 \pm 0.015$ \\
($n=10$, $7$, $30\times 22\,\mathrm{m}$) & & & $[0.0, 0.0]$ & $[-0.1058, -0.0679]$ & $[-0.2294, -0.0278]$ & & $[23.475, 23.521]$ \\
\bottomrule
\end{tabular}
\end{table*}

## 八、结果与讨论

### A. 连通分量等价性验证与开阔场景基准（$n=20$）

在 900 帧开阔轨迹逐帧检验中，$\operatorname{Comp}(G_{\mathrm{LGG}}(t))=\operatorname{Comp}(G_{\mathrm{LOS}}(t))$ 在 $900/900$ 帧上实现零失败，验证了定理 1。在 20 种子开阔基准测试中（表 II，图 3），完整控制器在 $20/20$ 种子中全部发现 6 台跟随者（$42.03 \pm 0.48\,\mathrm{s}$），维持 $100.0\% \pm 0.0\%$ 返航物理与平滑 LGG 连通率，零松弛 2-D CBF-QP 可行率达 $100.00\% \pm 0.00\%$。相比纯传输基线，完整控制器将最小机间安全净空提升了 $44.6\%$（从 $0.1185 \pm 0.0032\,\mathrm{m}$ 增至 $0.1715 \pm 0.0053\,\mathrm{m}$），同时将终端回收半径收紧了 $10.2\%$（从 $4.254 \pm 0.147\,\mathrm{m}$ 降至 $3.819 \pm 0.137\,\mathrm{m}$）。图 4 显示巡逻与返航期间相对跟踪误差一致有界，领导者停驻后误差平滑指数收缩，且局部 URED 平均速度 RMSE 稳定在 $0.0987 \pm 0.0019\,\mathrm{m/s}$。

![开阔场景 20 种子统计分布（每组控制器 $n=20$）：（a）活动网络最大直径；（b）终端围绕领导者的最大回收半径，展示原始种子散点与样本均值 $\pm$ 标准差。](results/connectivity_open_20seeds_summary.pdf){width=0.82\linewidth}

![开阔场景时域诊断（Seed 0）：（a）巡逻阶段（$t\le 45\,\mathrm{s}$）、返航阶段（$45<t\le 87\,\mathrm{s}$）及停驻回收阶段（$t>87\,\mathrm{s}$）的领导者相对均方根距离；（b）边局部 URED 相对速度估计均方根误差。](results/connectivity_convergence_diagnostic.pdf){width=0.82\linewidth}

### B. 稀疏非凸障碍物压力基准（$n=20$）

在 20 种子非凸障碍物压力场景中（表 II，图 5），$20/20$ 组实验全部发现 6 台跟随者（$42.72 \pm 0.62\,\mathrm{s}$）并保持 $100.0\%$ 返航物理与平滑 LGG 连通率，最小视线净空 $0.0801\,\mathrm{m} > c_{\min}=0.080\,\mathrm{m}$。得益于二维偏置点微分同胚消除了轮轴中心航向奇异性，**全部 20 组种子的墙体与机间安全净空均严格为正**：中心距墙净空均值 $0.2031 \pm 0.0021\,\mathrm{m}$，扣除 $0.14\,\mathrm{m}$ 车体与缓冲半径后的墙体净空裕度 $h_{\min}^{\mathrm{obs}}$ 为 $+0.0631 \pm 0.0021\,\mathrm{m}$（范围 $[+0.0608,+0.0670]\,\mathrm{m}$，95% 描述性 $t$ 区间 $[0.0622,0.0641]\,\mathrm{m}$，零越界碰撞），最小机间净空 $+0.0781\,\mathrm{m}$；零松弛 QP 可行率为 $98.97\% \pm 0.35\%$（峰值松弛残差均值 $0.0648 \pm 0.0205\,\mathrm{m/s}$）。

![稀疏非凸障碍物 20 种子压力测试诊断（$n=20$）：（a）高于 $0.14\,\mathrm{m}$ 阈值的最小墙体车体净空裕度；（b）高于 $0.20\,\mathrm{m}$ 的最小机间分离裕度；（c）零松弛二维 CBF-QP 可行率；（d）峰值 QP 松弛残差。](results/connectivity_obstacles_20seeds_summary.pdf){width=0.82\linewidth}

### C. 全尺寸 $30\,\mathrm{m}\times 22\,\mathrm{m}$ 办公楼多跳回收基准（$n=10$）

图 6 与表 II 展示了全尺寸办公楼地图中的 10 种子对比结果（7 台跟随者散布于多间办公室与最窄 $0.52\text{--}0.70\,\mathrm{m}$ 的门道后方）。在严格非对称信息边界下（跟随者完全无地图、无无线通信），本文四模块完整控制器在 $10/10$ 组种子中均成功发现全部 $7/7$ 台跟随者（$247.04 \pm 3.25\,\mathrm{s}$），并在 $255\,\mathrm{s}$ 巡逻阶段与 $145\,\mathrm{s}$ 返航回收阶段**全程保持 $100.00\% \pm 0.00\%$ 物理 LOS 连通率与平滑 LGG 连通率**。全部 10 组种子的墙体净空裕度均严格为正（$+0.0496 \pm 0.0195\,\mathrm{m}$，范围 $[+0.0084,+0.0605]\,\mathrm{m}$），机间分离裕度亦严格为正（$+0.0507 \pm 0.0179\,\mathrm{m}$，范围 $[+0.0264,+0.0854]\,\mathrm{m}$），实现零碰撞多跳穿越；领导者最终停驻于距离起点 $(-10.0,-8.0)\,\mathrm{m}$ 仅 $0.0718 \pm 0.0042\,\mathrm{m}$ 处，并将 7 台跟随者收拢于 $4.767 \pm 0.828\,\mathrm{m}$ 半径内。8 机单列穿越窄门瓶颈时的零松弛 QP 可行率为 $86.04\% \pm 1.63\%$（峰值软松弛 $0.398 \pm 0.070\,\mathrm{m/s}$）。相反，去除见证松弛 2-D CBF-QP 与领导者切向速度节拍的纯传输基线在巡逻阶段连通率跌至 $23.27\%$，返航阶段物理连通率在全部 10 组种子中崩溃为 **$0.00\%$**，并发生严重门框撞墙（$-0.0842\,\mathrm{m}$）与机间碰撞（$-0.1981\,\mathrm{m}$），受困跟随者最终滞留于距回收区 $23.495\,\mathrm{m}$ 处。

![全尺寸 $30\,\mathrm{m}\times 22\,\mathrm{m}$ 办公楼多跳回收基准结果：（a）Seed 0 空间运动轨迹及终端在回收区 $(-10,-8)\,\mathrm{m}$ 处收敛的 8 机平滑 LGG 连通链（绿边）；（b）完整控制器与纯传输基线在 10 种子上的发现率、巡逻/返航连通率与零松弛 QP 可行率对比；（c）各随机种子上的最小认证墙体、机间及视线净空裕度。](results/connectivity_office_retrieval_figure.pdf){width=0.98\linewidth}

### D. 敏感性扫描与拓扑切换 / 冗余边脱落消融

如图 7 与表 III 所示：1）观测噪声从 $\kappa_\epsilon=0$ 放大至 $3$ 倍基准噪声时（每档 $n=5$），全部 20 组实验保持 $100.0\%$ 返航连通率与 $100.0\%$ 零松弛 QP 可行率，URED 平均速度 RMSE 仅从 $0.0985\,\mathrm{m/s}$ 平缓升至 $0.1250\,\mathrm{m/s}$；2）跟随者规模从 $N_f=2$ 扩展至 $6$（每档 $n=5$）全程维持 $100.0\%$ 连通率与 $99.98\%\text{--}100.00\%$ QP 可行率；3）在非凸障碍消融中（$n=5$），由于平滑 LGG 与带裕度二值 LGG 共享噪声匹配 URED 与滞回裕度 $\delta_s$，二者在 900 帧内的支撑切换次数均处于低水平（平滑规则在 $\bar w>0.05$ 下为 $29.4 \pm 1.1$ 次，二值规则在 $\bar w>0.5$ 下为 $23.8 \pm 3.0$ 次），但平滑 LGG 消除了二值规则中 $\Delta\bar w\in\{0.5,1.0\}$ 的瞬时控制跳变，并将峰值网络直径从 $4.589 \pm 0.081\,\mathrm{m}$ 缩减至 $4.325 \pm 0.156\,\mathrm{m}$；4）在 $[50,55]\,\mathrm{s}$ 强行断开一条活动冗余 LOS 边的 10 种子测试中，$10/10$ 组实验均保持 $100.0\%$ 返航连通率与 $100.0\%$ 零松弛 QP 可行率。

![敏感性扫描诊断（每点 $n=5$ 种子，样本均值 $\pm$ 标准差）：（a）不同观测噪声倍率 $\kappa_\epsilon\in[0,3]$ 下的零松弛 QP 可行率与（b）URED 速度估计 RMSE；（c）不同跟随者数量 $N_f\in\{2,\dots,6\}$ 下的最晚发现时间与（d）最大网络直径。](results/connectivity_sweeps_combined.pdf){width=0.82\linewidth}

\begin{table}[!t]
\centering
\caption{消融与诊断实验汇总（样本均值 $\pm$ 标准差）}
\label{tab:zh_ablations}
\footnotesize
\setlength{\tabcolsep}{4.2pt}
\begin{tabular}{@{}lcccc@{}}
\toprule
诊断实验组 & 返航连通 (\%) & QP 可行率 (\%) & 核心指标 & 指标数值 \\
\midrule
平滑 LGG ($\tau_s=0.04$, $n=5$) & $100.0 \pm 0.0$ & $98.91 \pm 0.31$ & 峰值网络直径 (m) & $4.325 \pm 0.156$ \\
二值 LGG ($\tau_s\to 0^+$, $n=5$) & $100.0 \pm 0.0$ & $99.04 \pm 0.21$ & 峰值网络直径 (m) & $4.589 \pm 0.081$ \\
3 倍观测噪声 $\kappa_\epsilon=3.0$ ($n=5$) & $100.0 \pm 0.0$ & $100.00 \pm 0.00$ & URED 速度误差 & $0.1250\,\mathrm{m/s}$ \\
队伍规模 $N_f=6$ ($n=5$) & $100.0 \pm 0.0$ & $100.00 \pm 0.00$ & 最大网络直径 (m) & $4.133 \pm 0.047$ \\
5 秒冗余边脱落 ($n=10$) & $100.0 \pm 0.0$ & $100.00 \pm 0.00$ & 最小机间净空 & $+0.171\,\mathrm{m}$ \\
高频离散 $\Delta t=0.04\,\mathrm{s}$ ($n=3$) & $100.0 \pm 0.0$ & $100.00 \pm 0.00$ & 最小机间净空 & $+0.176\,\mathrm{m}$ \\
\bottomrule
\end{tabular}
\end{table}

## 九、局限性、溯源说明与结论

1. *条件 QP 可行性与零松弛形式化不变性的边界：* 定理 2 与定理 3 依赖假设 A5（零松弛可行性）。尽管 $\ell$-缓冲裕度使全部 50 组主实验保持严格正物理净空（零碰撞），但在 $0.52\text{--}0.70\,\mathrm{m}$ 办公楼窄门单列挤压期间出现了约 $13.96\%$ 的软松弛步（$\varepsilon_i\neq 0$），这些时间片属于软约束经验恢复而非无条件形式化不变性认证。
2. *覆盖可达性与永久断链边界：* 若待命机器人所在房间未被主动感知域 $\mathcal D_q$ 扫过，或外源扰动同时切断通往某一子图的全部 LOS 路径，则在无地图条件下无法确保发现或重连。
3. *实机物理迁移差距与可复现溯源：* 当前验证基于平面差速驱动仿真，尚未计入车轮打滑、机体相互遮挡相机视场及嵌入式延迟，开展搭载激光雷达与纯视觉标识的实机验证是下一步重点工作。本研究全套代码、随机种子 CSV/JSON 记录与审计清单均随档案提供，并遵循 Scientific Agent Skills 开源程序化核验规范构建 [@kassis2026skills]；外部文献全文页码与作者投稿声明仍保留为待责任作者人工签字状态（`submission_ready: false`）。

## 附录 A、核心定理证明概要

**引理 1 与定理 1 证明概要：** 由 $\operatorname{smax}_\kappa(a,b)>\max(a,b)$ 知任意候选见证对最小应力活动邻居 $j^\star$ 均有 $s_{imj^\star}^{\mathrm{br}}\ge s_{im}\ge s_{ij^\star}$，从而 $(s_{ij^\star}-s_{imj^\star}^{\mathrm{br}}-\delta_s)/\tau_s\le-\delta_s/\tau_s<0$，$\phi_{ij^\star m}=0$，证得 $w_{ij^\star}=\chi_{ij^\star}$。对任意被完全释放的物理边 $(i,j)\in\mathcal E_{\mathrm{LOS}}\setminus\mathcal E_{\mathrm{core}}$，必存在见证节点 $m$ 使 $\phi_{ijm}=1$；由假设 A3 与 A7 推出两跳桥 $(i,m),(m,j)\in\mathcal E_{\mathrm{LOS}}$ 且 $\max(s_{im}^{\mathrm{true}},s_{mj}^{\mathrm{true}})\le s_{ij}^{\mathrm{true}}-(\delta_s-2\bar\sigma_s)-\tau_s < s_{ij}^{\mathrm{true}}$。按真实应力降序递归替换有限步后必终止于 $\mathcal E_{\mathrm{core}}$ 内部通路，故连通分量完全一致。 $\square$

**引理 2、定理 2 与定理 3 证明概要：** 由标准正交标架 $\{t_i,n_i\}$ 直接算得 $\det M(\theta_i)=\ell>0$；利用 $\|q_i-p_i\|_2=\ell$、$d_{\mathrm{obs}}$ 的 1-Lipschitz 性质及式 (2) 的光滑下界传递轮轴中心安全裕度。在 A1--A7 下，未松弛桥接边满足 $M_a(1-w_{ij})=0$ 故正向不变，受见证松弛的冗余弦仅在更低应力两跳桥存续时释放，结合有限次单步激活归纳即得全局连通。在 A6 与 A8 下，利用预解式恒等式 $(M+K)^{-1}-M^{-1}=-(M+K)^{-1}KM^{-1}$ 界定有向权重微扰项 $\le k_p\chi_{\bar\ell}\bar\ell$，对与拓扑无关的公共 Lyapunov 函数 $V(e)=\frac12\|e\|_2^2$ 求导得 $\dot V\le -a_\Delta V+\frac{b_\Delta^2}{2a_\Delta}\|q\|_2^2$，分段积分并计入至多 $N_f$ 次激活有界重置即得式 (10) 及停驻回收收敛邻域。 $\square$

## 参考文献
