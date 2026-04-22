# 倒立摆本地 Simulink 仿真包（基于你提供的试验台模型）

这个包不是直接导出的 `.slx`，而是一个 **一键生成 Simulink 模型的 MATLAB 脚本**。  
原因很简单：当前环境不能运行 MATLAB/Simulink，因此我没法在这里真实调用 `save_system` 生成可验证的 `.slx`。  
不过你在本地 MATLAB 里运行脚本后，会自动生成：

- `cart_pendulum_fuzzy_sim.slx`

## 1. 模型来源

根据你发来的图片，我整理出两套模型。

### 1.1 摆杆角度与小车位移传递函数
\[
\frac{\Phi(s)}{X(s)}=\frac{0.02725 s^2}{0.0102125 s^2-0.26705}
\]

### 1.2 摆杆角度与小车加速度传递函数
\[
\frac{\Phi(s)}{V(s)}=\frac{0.02725}{0.0102125 s^2-0.26705}
\]

### 1.3 以外界作用力为输入的状态空间模型
\[
\dot{x} = A_f x + B_f u
\]

其中

\[
A_f =
\begin{bmatrix}
0 & 1 & 0 & 0\\
0 & -0.0883167 & 0.629317 & 0\\
0 & 0 & 0 & 1\\
0 & -0.235655 & 27.8285 & 0
\end{bmatrix},
\quad
B_f =
\begin{bmatrix}
0\\
0.883167\\
0\\
2.35655
\end{bmatrix}
\]

\[
C =
\begin{bmatrix}
1 & 0 & 0 & 0\\
0 & 0 & 1 & 0
\end{bmatrix},
\quad
D =
\begin{bmatrix}
0\\
0
\end{bmatrix}
\]

### 1.4 以小车加速度为输入的状态空间模型
这个更适合直接替代你现有的 `LQR -> Acc -> Real Control` 这条链路做本地仿真：

\[
\dot{x} = A_a x + B_a u
\]

\[
A_a =
\begin{bmatrix}
0 & 1 & 0 & 0\\
0 & 0 & 0 & 0\\
0 & 0 & 0 & 1\\
0 & 0 & 29.4 & 0
\end{bmatrix},
\quad
B_a =
\begin{bmatrix}
0\\
1\\
0\\
3
\end{bmatrix}
\]

输出默认使用完整状态：
\[
y = [x,\dot{x},\tilde{\phi},\dot{\tilde{\phi}}]^T
\]

这里 `tilde_phi` 是**相对直立平衡点的小角度偏差**，也就是：

- `tilde_phi = phi_abs - pi`

而试验台原图里 `Angle Ref = pi`，说明硬件读到的是**绝对角度**。  
因此脚本里同时会给出：

- `theta_small = tilde_phi`
- `theta_abs = theta_small + pi`

这样你后面做 fuzzy 时可以自由选：
- 直接用 `theta_small` 做小角度控制
- 或仿照原工程，用 `theta_abs` 与 `pi` 做误差

---

## 2. 自动生成的 Simulink 模型结构

脚本会生成一个本地仿真模型，核心结构大致是：

- `Step_x_ref`：位置参考
- `Controller`：控制器总框架
  - `LQR_from_screenshot`：按你截图里的增益搭了一个基线分支
  - `Fuzzy_Controller`：空白占位分支，等你替换成模糊控制器
  - `Manual Switch`：LQR / Fuzzy 二选一
- `Plant_Accel_Input`：以小车加速度为输入的倒立摆模型
- `Scope_Main`：看 `x / theta_abs / theta_small / a_cmd`
- `To Workspace`：导出主要信号

默认初值给了一个小扰动：
- `theta_small(0) = 3 deg`

这样你一运行就能看到系统是否会被控制器拉回去。

---

## 3. 如何使用

在 MATLAB 当前目录切到这个包所在目录后，运行：

```matlab
build_cart_pendulum_fuzzy_sim
```

运行结束后会自动生成并打开：

```matlab
cart_pendulum_fuzzy_sim.slx
```

---

## 4. 关于 LQR 分支

我根据你截图里的参数，放了一个基线 LQR 分支：

- `Kx = -31.623`
- `Kxd = -20.151`
- `Ka = 72.718`
- `Kad = 13.155`

实现方式是按原图思路对误差进行控制：

- `e_x = x_ref - x`
- `de_x = -xdot`
- `e_theta = -theta_small`
- `de_theta = -thetadot`

然后

\[
a_{cmd} = K_x e_x + K_{xd} \dot{e}_x + K_a e_\theta + K_{ad}\dot{e}_\theta
\]

> 注意：由于你给我的只是照片，不是原始 `.mdl/.slx`，这个基线分支**极大概率是接近原工程，但不保证百分之百符号方向完全一致**。  
> 如果出现一上电就发散，只需要把角度项或总输出整体改个符号再试。

---

## 5. 你后面接 Fuzzy 时的建议

你现在先在本地仿真调 fuzzy，最省事的接法是：

### 当前工程里的 fuzzy 实现

仓库现在已经补上一版**双环 fuzzy 初始实现**，入口文件是：

- `cart_pendulum_fuzzy_controller.m`

控制思路是：

- 外环：`e_x, de_x -> theta_ref_small`
- 内环：`theta_ref_small` 与当前 `theta_small` 合成误差，再输出 `a_cmd`

之所以这样做，是因为倒立摆里“稳摆”和“挪车”本来就是两个强弱不同的目标。  
直接做单个四输入 fuzzy 虽然形式上更像“替换 LQR”，但初始规则通常更难调。

当前 `build_cart_pendulum_fuzzy_sim.m` 生成的 `Fuzzy_Controller` 已经不再是零输出占位，而是会调用：

```matlab
cart_pendulum_fuzzy_controller(e_x, de_x, e_theta, de_theta, a_sat)
```

这版实现**不依赖 Fuzzy Logic Toolbox**，适合先在本地把闭环方向跑通。

### 如何先试起来

1. 生成/刷新 Simulink 模型

```matlab
build_cart_pendulum_fuzzy_sim
```

2. 在 `Controller` 子系统中把 `Manual Switch` 切到 Fuzzy 分支

3. 直接运行模型，先看小扰动稳摆是否成立

4. 若想先不跑 Simulink，也可以直接执行：

```matlab
demo_cart_pendulum_fuzzy_compare
```

它会对比截图 LQR 和当前双环 fuzzy 的响应。

### 后面上实验台前建议做的事

1. 先把 `x_err_scale / x_rate_scale / theta_err_scale / theta_rate_scale` 调到与你台架量级一致  
2. 再逐步放大 `theta_ref_max`，不要一开始就让位置环给太大摆角参考  
3. 等本地仿真够稳后，再考虑把 `Interpreted MATLAB Fcn` 换成 `MATLAB Function` 或 FIS 模块，用于更稳妥的实时部署

---

## 6. 文件说明

- `build_cart_pendulum_fuzzy_sim.m`：一键生成 Simulink 模型
- `README_中文.md`：本说明文件

---

## 7. 我建议你下一步怎么做

1. 先运行脚本，确认本地 `slx` 能正常生成  
2. 先用 LQR 分支确认模型闭环大致稳定  
3. 再把 `Fuzzy_Controller` 子系统内部替换成你的 fuzzy 实现  
4. 先从小扰动稳摆开始，不要一上来做大位移跟踪

如果你后面要，我可以继续给你补一版：

- **直接可填入 Fuzzy Logic Toolbox 的初始 FIS 设计**
- 或者 **MATLAB 脚本自动生成 `.fis` 文件**
- 或者 **把这个模型再改成双环 fuzzy 版本**
