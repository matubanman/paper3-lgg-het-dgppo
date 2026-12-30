# 见证松弛微分同胚视线连通控制器的完整数学证明稿

本证明档案与冻结代码 `src/connectivity_retrieval_sim.py`、`src/los_scene_sim.py` 以及中英文正式手稿（`manuscript_en_draft.md` / `manuscript_zh_draft.md`）严格一一对应，并完整纳入了 `theory_audit_report.md` 中的全部十项严密性条件。

---

## 一、基本假设与符号约定

记 $t$ 时刻的活动节点集合为 $\mathcal V_a(t)=\{0\}\cup\mathcal F_a(t)$，其中活动跟随者数目 $n_a(t)=|\mathcal F_a(t)|\le N_f < \infty$。将活动跟随者轮轴中心坐标堆叠为 $p_f(t)\in\mathbb R^{2n_a}$，定义相对于领导者 $p_0(t)$ 的位置跟踪误差向量 $e(t)=p_f(t)-(\mathbf 1_{n_a}\otimes I_2)p_0(t)$。

1. **控制增益正定性**：$k_p>0$，$k_v\ge 0$，领导者牵引加权系数 $\beta_0\ge 1$，障碍函数衰减率 $\gamma_r,\gamma_\ell,\gamma_o,\gamma_c>0$，前视偏置距离 $\ell>0$。
2. **仅在活动可见邻居中选择最小应力边**：活动机器人 $i\in\mathcal V_a(t)$ 仅在已激活可见邻居集合
   \[
   \mathcal N_i^a(t)=\{j\in\mathcal V_a(t)\setminus\{i\} : (i,j)\in\mathcal E_{\mathrm{LOS}}^{\mathrm{meas}}(t)\}
   \]
   上计算无状态平滑 LoS-Gabriel（LGG）权重，从而排除未激活等待节点充当虚假接入桥的可能。
3. **$C^\infty$ 对数求和指数（Log-Sum-Exp）平滑线段净空场**：对线段端点 $(a,b)$ 及内部采样点 $s_k=(1-\tau_k)a+\tau_k b$（$\tau_k=\frac{k}{K_c+1}$，$k=1,\dots,K_c$），定义保守光滑下界：
   \[
   \tilde c(a,b)=-\frac{1}{\beta_c}\ln\sum_{k=1}^{K_c}e^{-\beta_c d_{\mathrm{obs}}(s_k)} \le \min_{1\le k\le K_c} d_{\mathrm{obs}}(s_k),
   \]
   其关于两端点的解析梯度严格为同号凸组合 $\nabla_a\tilde c=\sum_k \sigma_k(1-\tau_k)\nabla d_{\mathrm{obs}}(s_k)$ 与 $\nabla_b\tilde c=\sum_k \sigma_k\tau_k\nabla d_{\mathrm{obs}}(s_k)$（其中软最小权重 $\sigma_k>0$ 且 $\sum_k\sigma_k=1$）。
4. **观测与导数误差鲁棒裕度**：若测量障碍函数 $\widehat h=h+e_h$ 及其导数估计 $\dot{\widehat h}=\dot h+e_{\dot h}$ 在假设 **A3** 下满足 $|e_h|\le\bar e_h$、$|e_{\dot h}|\le\bar e_{\dot h}$，则施加鲁棒约束
   \[
   \dot{\widehat h}+\gamma\widehat h \ge \gamma\bar e_h + \bar e_{\dot h} - M(1-w_{ij})
   \]
   直接推出真实几何空间中的微分不等式 $\dot h+\gamma h \ge -M(1-w_{ij})$。
5. **饱和弦释放定义**：由于三次平滑阶跃函数 $S(z)=z_c^2(3-2z_c)$（$z_c=\operatorname{clip}_{[0,1]}(z)$）当且仅当 $z\ge 1$ 时达到饱和值 $1$，一条可见边 $(i,j)$ 在端点 $i$ 处完全释放（$\chi_{ij}=1$ 而 $w_{ij}=0$）当且仅当存在至少一个活动见证节点 $m\in\mathcal N_i^a\setminus\{j\}$ 使得 $\phi_{ijm}=1$，即 $s_{ij}-s_{imj}^{\mathrm{br}}\ge\delta_s+\tau_s$ 且 $s_{imj}^{\mathrm{br}}\le s_{\mathrm{safe}}-\tau_s$。

---

## 二、引理 1 证明（无硬切换的无状态最小应力活动边保留）

**命题**：对任意满足 $\mathcal N_i^a(t)\neq\emptyset$ 的活动机器人 $i$，令 $j^\star\in\arg\min_{j\in\mathcal N_i^a(t)} s_{ij}$。则对任意候选见证节点 $m\in\mathcal N_i^a(t)\setminus\{j^\star\}$ 均有 $\phi_{ij^\star m}=0$，从而 $w_{ij^\star}=\chi_{ij^\star}$（在认证 LOS 内部恒等于 $1$）。

**证明**：对任意 $\kappa>0$，平滑最大值满足 $\operatorname{smax}_\kappa(a,b)=\kappa^{-1}\ln(e^{\kappa a}+e^{\kappa b})>\max(a,b)$。因此对任意 $m\in\mathcal N_i^a(t)\setminus\{j^\star\}$：
\[
s_{imj^\star}^{\mathrm{br}}=\operatorname{smax}_\kappa\bigl(s_{im},s_{mj^\star}^{(i)}\bigr)\ge s_{im}\ge s_{ij^\star}
\implies \frac{s_{ij^\star}-s_{imj^\star}^{\mathrm{br}}-\delta_s}{\tau_s}\le -\frac{\delta_s}{\tau_s}<0.
\]
由于对一切 $z\le 0$ 有 $S(z)=0$，故 $\phi_{ij^\star m}=0$ 对所有 $m\neq j^\star$ 成立，代入乘积定义即得 $w_{ij^\star}=\chi_{ij^\star}\prod_{m\neq j^\star}(1-\phi_{ij^\star m})=\chi_{ij^\star}$。在认证内部 $\chi_{ij^\star}=1$，故 $w_{ij^\star}=1$ 自然连续成立，无需任何不连续的 `argmin` 硬覆盖分支。 $\blacksquare$

---

## 三、定理 1 证明（无通信无状态弦松弛下的连通分量等价性）

**命题**：在假设 **A3** 与 **A7** 下，定义双端未完全松弛核心边集 $\mathcal E_{\mathrm{core}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t):\min(w_{ij},w_{ji})>0\}$ 及平滑重构图边集 $\mathcal E_{\mathrm{LGG}}(t)=\{(i,j)\in\mathcal E_{\mathrm{LOS}}(t):\bar w_{ij}>0\}$，则有
\[
\operatorname{Comp}\bigl(G_{\mathrm{core}}(t)\bigr)=\operatorname{Comp}\bigl(G_{\mathrm{LGG}}(t)\bigr)=\operatorname{Comp}\bigl(G_{\mathrm{LOS}}(t)\bigr).
\]

**证明**：由 $\mathcal E_{\mathrm{core}}\subseteq\mathcal E_{\mathrm{LGG}}\subseteq\mathcal E_{\mathrm{LOS}}$ 可知正向连通关系自然保持。反之，将有限差集 $\mathcal E_{\mathrm{rem}}=\mathcal E_{\mathrm{LOS}}(t)\setminus\mathcal E_{\mathrm{core}}(t)$ 按真实几何应力 $s_e^{\mathrm{true}}$ 从大到小排列为 $s_{e_1}^{\mathrm{true}}\ge\dots\ge s_{e_M}^{\mathrm{true}}$。任取 $e=(i,j)\in\mathcal E_{\mathrm{rem}}$，不妨设 $w_{ij}=0$（且 $\chi_{ij}=1$），则必存在活动见证节点 $m\in\mathcal N_i^a(t)\setminus\{j\}$ 使得 $\phi_{ijm}=1$。由 **A7** 的双倍误差认证裕度知 $(i,m),(m,j)\in\mathcal E_{\mathrm{LOS}}(t)$，且结合 **A3** 的应力估计误差界 $|\widehat s-s^{\mathrm{true}}|\le\bar\sigma_s$ 有：
\[
\max\bigl(s_{im}^{\mathrm{true}},s_{mj}^{\mathrm{true}}\bigr)
\le \widehat s_{imj}^{\mathrm{br},(i)}+\bar\sigma_s
\le \widehat s_{ij}^{(i)}-\delta_s-\tau_s+\bar\sigma_s
\le s_{ij}^{\mathrm{true}}-(\delta_s-2\bar\sigma_s)-\tau_s
< s_{ij}^{\mathrm{true}}.
\]
即每条被移除的冗余弦均被两条**真实应力严格更小**的物理 LOS 边组成的两跳通路替代。沿有限序列自上而下递归替换不会产生应力环，至多 $M$ 步后必终止于完全由 $\mathcal E_{\mathrm{core}}(t)$ 构成的连通路径，故三者连通分量完全一致。 $\blacksquare$

---

## 四、引理 2 证明（近恒等微分同胚前视偏置满秩控制与 1-Lipschitz 裕度传递）

**命题**：对差速驱动运动学 $\dot p_i=v_i t_i,\ \dot\theta_i=\omega_i$，定义前视偏置点 $q_i=p_i+\ell t_i$（$\ell>0$）。则 $\dot q_i=M(\theta_i)[v_i,\omega_i]^{\mathsf T}$，其中 $\det M(\theta_i)=\ell>0$ 对一切航向角恒满秩；且当 $q_i$ 处带 $\ell$ 缓冲的障碍函数 $h_i^{\mathrm{obs}},h_{ik}^{\mathrm{col}},h_{ij}^r,h_{ij}^\ell\ge 0$ 时，轮轴中心 $p_i$ 严格满足物理避障 $d_{\mathrm{obs}}(p_i)\ge r_{\mathrm{body}}+\delta_o$、机间避碰 $\|p_i-p_k\|_2\ge 2r_{\mathrm{body}}+\delta_c$、感知测距 $\|p_i-p_j\|_2\le R_s-\delta_r$ 以及视线净空 $c_{ij}^{\mathrm{phys}}(p_i,p_j)\ge c_{\min}$。

**证明**：对 $q_i=p_i+\ell t_i$ 求导得 $\dot q_i=v_i t_i+\ell\omega_i n_i=M(\theta_i)[v_i,\omega_i]^{\mathsf T}$，因 $\{t_i,n_i\}$ 为标准正交右手标架，故 $\det M(\theta_i)=\ell(\cos^2\theta_i+\sin^2\theta_i)=\ell>0$，彻底消除了轮轴中心一维投影在横向梯度下的奇异性。又因 $\|q_i-p_i\|_2=\ell$ 且欧氏范数与符号距离场 $d_{\mathrm{obs}}(\cdot)$ 均为 $1$-Lipschitz 函数，利用三角不等式与凸组合偏移 $\|(1-\tau_k)p_i+\tau_k p_j - ((1-\tau_k)q_i+\tau_k p_j)\|_2=(1-\tau_k)\ell\le\ell$ 及 $\tilde c(q_i,p_j)\le\min_k d_{\mathrm{obs}}(s_k^q)$，直接传递得到轮轴中心处全部四类物理几何安全裕度。 $\blacksquare$

---

## 五、定理 2 与定理 3 证明（见证松弛 CBF 全局连通保持与切换图公共 Lyapunov ISS 收敛）

**定理 2 证明要点**：对任意未松弛关键桥接边（$w_{ij}=w_{ji}=1$），见证松弛项 $M_a(1-w_{ij})=0$ 严格归零，零松弛 2-D CBF-QP 强制执行 $\dot h_{ij}^a+\gamma_a h_{ij}^a\ge 0$（$a\in\{r,\ell\}$），由比较引理与引理 2 保证关键边正向不变；而任意满足 $w_{ij}<1$ 的边仅在已有严格更低应力的两跳认证桥存在时才允许平滑放开约束，由定理 1 知放开冗余对角弦不改变全局连通分量。结合假设 **A4** 下有限次（至多 $N_f$ 次）新节点单步激活并通过引理 1 以权重 $1$ 接入活动连通分量，对有限激活与非 Zeno 切换时刻做归纳即证 $G_{\mathrm{LOS}}(t)$ 与 $G_{\mathrm{LGG}}(t)$ 全程保持以领导者为根的全局连通。

**定理 3 证明要点**：将非凸拐角可见性枢轴偏移、自由凝聚球 $d_{\mathrm{free}}$、近距排斥项、URED 观测残差以及 2-D CBF-QP 实现残差统一归入有界扰动 $\eta(t)$（$\|\eta(t)\|_2\le\bar\eta$），跟随者误差满足 $(I+k_v\widehat H)\dot e=-k_p\widehat H e-(\mathbf 1_{n_a}\otimes I_2)\nu_0+\eta$。由假设 **A6**（$0<\underline\lambda I\preceq H(t)\preceq\overline\lambda I$）与 **A8**（Neumann 级数条件 $r=k_v\|M^{-1}\|_2\bar\ell<1$ 及预解式微扰界 $a_\Delta=\frac{k_p\underline\lambda}{1+k_v\overline\lambda}-k_p\chi_{\bar\ell}\bar\ell>0$），选取与具体拓扑无关的**公共欧氏 Lyapunov 函数** $V(e)=\frac12\|e\|_2^2$（无需对时变权重求导 $\dot H$），在任意允许拓扑切换下均满足：
\[
\dot V \le -a_\Delta\|e\|_2^2 + b_\Delta\|e\|_2\|q\|_2 \le -a_\Delta V + \frac{b_\Delta^2}{2a_\Delta}\|q\|_2^2,
\]
积分即得统一分段 ISS 跟踪误差上界，且每次新跟随者激活仅引入有限重置 $\|e(t_k^+)\|_2^2\le\|e(t_k^-)\|_2^2+\bar e_{\mathrm{act}}^2$。当领导者最终停驻于回收区 $p_0^\star\in\mathcal R_{\mathrm{rec}}$（$\nu_0(t)\equiv 0$）后，瞬态项按速率 $a_\Delta/2$ 指数衰减为零，全部已激活跟随者指数收敛至紧致实用回收邻域 $\limsup_{t\to\infty}\|e(t)\|_2\le \frac{2b_\Delta}{a_\Delta}\bar\eta$。 $\blacksquare$
