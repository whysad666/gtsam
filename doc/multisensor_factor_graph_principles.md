# 多源融合因子图优化原理说明

## 1. 系统状态定义

本文采用因子图优化方法融合惯性、卫星、视觉与测距信息。系统状态由载体位姿、速度、IMU 零偏以及视觉路标点组成：

$$
\mathcal{X}
=
\left\{
\mathbf{T}_{WB_k},
\mathbf{v}_{W_k},
\mathbf{b}_{a_k},
\mathbf{b}_{g_k},
\mathbf{P}_{l_j}
\right\}
$$

其中，$\mathbf{T}_{WB_k}$ 表示第 $k$ 时刻载体坐标系相对于世界坐标系的位姿，$\mathbf{v}_{W_k}$ 为速度，$\mathbf{b}_{a_k}$ 和 $\mathbf{b}_{g_k}$ 分别为加速度计零偏和陀螺仪零偏，$\mathbf{P}_{l_j}$ 为第 $j$ 个视觉路标点。

位姿表示为：

$$
\mathbf{T}_{WB}
=
\left[
\mathbf{R}_{WB},
\mathbf{p}_{WB}
\right]
\in SE(3)
$$

## 2. 因子图最大后验估计

给定全部观测 $\mathcal{Z}$，系统通过最大后验估计求解最优状态：

$$
\mathcal{X}^{*}
=
\arg\max_{\mathcal{X}}
p(\mathcal{X}|\mathcal{Z})
$$

在条件独立假设下，后验概率可分解为多个因子的乘积：

$$
p(\mathcal{X}|\mathcal{Z})
\propto
p(\mathcal{X}_0)
\prod f_{\text{imu}}
\prod f_{\text{gnss}}
\prod f_{\text{vis}}
\prod f_{\text{range}}
$$

因此，优化问题可写为非线性最小二乘形式：

$$
\mathcal{X}^{*}
=
\arg\min_{\mathcal{X}}
\left(
\|\mathbf{r}_{0}\|_{\Sigma_0}^{2}
+
\sum \|\mathbf{r}_{\text{imu}}\|_{\Sigma_{\text{imu}}}^{2}
+
\sum \|\mathbf{r}_{\text{gnss}}\|_{\Sigma_{\text{gnss}}}^{2}
+
\sum \rho(\|\mathbf{r}_{\text{vis}}\|_{\Sigma_{\text{vis}}}^{2})
+
\sum \rho(\|\mathbf{r}_{\text{range}}\|_{\Sigma_{\text{range}}}^{2})
\right)
$$

其中，加权残差定义为：

$$
\|\mathbf{r}\|_{\Sigma}^{2}
=
\mathbf{r}^{T}
\Sigma^{-1}
\mathbf{r}
$$

$\rho(\cdot)$ 为鲁棒核函数，用于抑制视觉误匹配、UWB 非视距传播等异常观测。

## 3. 惯性因子

IMU 测量模型为：

$$
\tilde{\boldsymbol{\omega}}_t
=
\boldsymbol{\omega}_t
+
\mathbf{b}_{g_t}
+
\mathbf{n}_{g_t}
$$

$$
\tilde{\mathbf{a}}_t
=
\mathbf{R}_{WB_t}^{T}
(\mathbf{a}_{W_t}-\mathbf{g})
+
\mathbf{b}_{a_t}
+
\mathbf{n}_{a_t}
$$

对关键帧 $i$ 与 $j$ 之间的高频 IMU 数据进行预积分，得到：

$$
\Delta \tilde{\mathbf{R}}_{ij},
\quad
\Delta \tilde{\mathbf{v}}_{ij},
\quad
\Delta \tilde{\mathbf{p}}_{ij}
$$

预积分运动模型为：

$$
\mathbf{R}_{WB_j}
=
\mathbf{R}_{WB_i}
\Delta \mathbf{R}_{ij}
$$

$$
\mathbf{v}_{W_j}
=
\mathbf{v}_{W_i}
+
\mathbf{g}\Delta t_{ij}
+
\mathbf{R}_{WB_i}
\Delta \mathbf{v}_{ij}
$$

$$
\mathbf{p}_{WB_j}
=
\mathbf{p}_{WB_i}
+
\mathbf{v}_{W_i}\Delta t_{ij}
+
\frac{1}{2}\mathbf{g}\Delta t_{ij}^{2}
+
\mathbf{R}_{WB_i}
\Delta \mathbf{p}_{ij}
$$

对应的 IMU 预积分残差为：

$$
\mathbf{r}_{R_{ij}}
=
\mathrm{Log}
\left(
\Delta \tilde{\mathbf{R}}_{ij}^{T}
\mathbf{R}_{WB_i}^{T}
\mathbf{R}_{WB_j}
\right)
$$

$$
\mathbf{r}_{v_{ij}}
=
\mathbf{R}_{WB_i}^{T}
\left(
\mathbf{v}_{W_j}
-
\mathbf{v}_{W_i}
-
\mathbf{g}\Delta t_{ij}
\right)
-
\Delta \tilde{\mathbf{v}}_{ij}
$$

$$
\mathbf{r}_{p_{ij}}
=
\mathbf{R}_{WB_i}^{T}
\left(
\mathbf{p}_{WB_j}
-
\mathbf{p}_{WB_i}
-
\mathbf{v}_{W_i}\Delta t_{ij}
-
\frac{1}{2}\mathbf{g}\Delta t_{ij}^{2}
\right)
-
\Delta \tilde{\mathbf{p}}_{ij}
$$

IMU 零偏随机游走残差为：

$$
\mathbf{r}_{b_{ij}}
=
\begin{bmatrix}
\mathbf{b}_{a_j}-\mathbf{b}_{a_i} \\
\mathbf{b}_{g_j}-\mathbf{b}_{g_i}
\end{bmatrix}
$$

因此，惯性因子的整体残差为：

$$
\mathbf{r}_{\text{imu}}
=
\begin{bmatrix}
\mathbf{r}_{R_{ij}} \\
\mathbf{r}_{v_{ij}} \\
\mathbf{r}_{p_{ij}} \\
\mathbf{r}_{b_{ij}}
\end{bmatrix}
$$

## 4. 卫星定位因子

GNSS 提供载体在全局坐标系下的位置观测。将经纬高转换到局部 ENU 或世界坐标系后，得到位置观测：

$$
\mathbf{z}_{\text{gnss}}
\in
\mathbb{R}^{3}
$$

若 GNSS 天线相对于 IMU 坐标系存在杆臂 $\mathbf{p}_{BG}$，则天线位置预测为：

$$
\hat{\mathbf{z}}_{\text{gnss}}
=
\mathbf{p}_{WB}
+
\mathbf{R}_{WB}
\mathbf{p}_{BG}
$$

卫星定位因子的残差为：

$$
\mathbf{r}_{\text{gnss}}
=
\hat{\mathbf{z}}_{\text{gnss}}
-
\mathbf{z}_{\text{gnss}}
$$

当忽略杆臂或观测已经转换至 IMU 中心时，可简化为：

$$
\mathbf{r}_{\text{gnss}}
=
\mathbf{p}_{WB}
-
\mathbf{z}_{\text{gnss}}
$$

卫星因子为系统提供全局位置约束，能够抑制 IMU 长时间积分漂移，并为视觉与测距约束提供全局尺度参考。

## 5. 视觉因子

视觉因子基于三维路标点与二维像素观测之间的重投影误差建立约束。设世界坐标系下路标点为 $\mathbf{P}_{l}^{W}$，相机与 IMU 之间的外参为 $\mathbf{T}_{BC}$，则路标点在相机坐标系下为：

$$
\mathbf{P}_{l}^{C}
=
\mathbf{T}_{CB}
\mathbf{T}_{BW}
\mathbf{P}_{l}^{W}
$$

针孔相机投影模型为：

$$
\pi(\mathbf{P}^{C})
=
\begin{bmatrix}
f_x X/Z + c_x \\
f_y Y/Z + c_y
\end{bmatrix}
$$

其中：

$$
\mathbf{P}^{C}
=
\begin{bmatrix}
X \\
Y \\
Z
\end{bmatrix}
$$

图像特征点观测为：

$$
\mathbf{z}_{kl}
=
\begin{bmatrix}
u_{kl} \\
v_{kl}
\end{bmatrix}
$$

视觉重投影残差定义为：

$$
\mathbf{r}_{\text{vis}}
=
\pi
\left(
\mathbf{T}_{CB}
\mathbf{T}_{BW_k}
\mathbf{P}_{l}^{W}
\right)
-
\mathbf{z}_{kl}
$$

视觉因子不能直接由原始图像构建，需要先通过特征提取、特征匹配和轨迹跟踪获得像素观测。对于单目视觉系统，尺度本身不可观，因此通常需要结合 IMU、GNSS 或测距因子恢复真实尺度。

## 6. 测距因子

测距因子用于描述载体与已知锚点之间的距离约束。设第 $m$ 个锚点在世界坐标系下的位置为：

$$
\mathbf{a}_{m}^{W}
$$

UWB 标签相对于 IMU 坐标系的杆臂为：

$$
\mathbf{p}_{BU}
$$

则标签在世界坐标系下的位置为：

$$
\mathbf{p}_{WU}
=
\mathbf{p}_{WB}
+
\mathbf{R}_{WB}
\mathbf{p}_{BU}
$$

预测测距值为：

$$
\hat{d}_{m}
=
\left\|
\mathbf{p}_{WU}
-
\mathbf{a}_{m}^{W}
\right\|
$$

若考虑测距系统偏差，可进一步写为：

$$
\hat{d}_{m}
=
\left\|
\mathbf{p}_{WU}
-
\mathbf{a}_{m}^{W}
\right\|
+
\delta_m
$$

其中，$\delta_m$ 表示天线延迟、时钟误差或固定测距偏差。给定实际测距观测 $z_m$，测距残差为：

$$
r_{\text{range}}
=
\hat{d}_{m}
-
z_m
$$

测距因子可以在 GNSS 遮挡、视觉退化或 IMU 漂移累积时提供额外几何约束。由于 UWB 测距易受非视距传播和多径效应影响，通常需要使用鲁棒核函数降低异常测距对优化结果的影响。

## 7. 非线性优化求解

因子图中的各类残差函数通常为非线性函数。优化时，在当前状态估计附近对残差进行一阶线性化：

$$
\mathbf{r}(\mathcal{X}\boxplus\delta)
\approx
\mathbf{r}(\mathcal{X})
+
\mathbf{J}\delta
$$

其中，$\delta$ 为状态增量，$\mathbf{J}$ 为残差关于状态变量的雅可比矩阵。由此可得正规方程：

$$
\left(
\mathbf{J}^{T}
\mathbf{\Omega}
\mathbf{J}
\right)
\delta
=
-
\mathbf{J}^{T}
\mathbf{\Omega}
\mathbf{r}
$$

其中：

$$
\mathbf{\Omega}
=
\Sigma^{-1}
$$

求解增量 $\delta$ 后，通过流形更新得到新的状态估计：

$$
\mathcal{X}
\leftarrow
\mathcal{X}
\boxplus
\delta
$$

通过 Gauss-Newton、Levenberg-Marquardt 或 iSAM2 等优化方法迭代求解，即可获得融合惯性、卫星、视觉与测距观测的最优状态估计。
