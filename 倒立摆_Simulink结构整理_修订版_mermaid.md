# 倒立摆试验台 Simulink 结构整理（修订版）

> 依据你提供的截图，仅整理**结构图 + 简单解释**，并尽量贴近原图。  
> 其中第一张顶层结构图改为 **Mermaid**。

---

## 1. 顶层结构图（Mermaid）

```mermaid
flowchart LR
    init["Initialize<br/>GT400-SV"]

    pref["Pos Ref.<br/>0.0"]
    aref["Angle Ref.<br/>pi"]

    sum1["Σ<br/>+  -"]
    sum2["Σ<br/>+  -"]

    wrap["-pi~pi"]
    dpos["du/dt"]
    dang["du/dt"]

    bus["状态汇总"]
    lqr["LQR Controller"]
    sum3["Σ<br/>+"]

    sine["Sine Wave"]
    real["Real Control"]

    scope["Scope1"]

    posfb["Pos"]
    angfb["Angle"]

    pref --> sum1
    posfb --> sum1

    aref --> sum2
    angfb --> sum2

    sum1 --> dpos
    sum1 --> bus
    dpos --> bus

    sum2 --> wrap
    sum2 --> dang
    wrap --> bus
    dang --> bus

    bus --> lqr
    lqr --> sum3
    sine --> sum3
    sum3 --> real

    real --> posfb
    real --> angfb

    posfb --> scope
    angfb --> scope
```

### 简单解释
- `Pos Ref.` 与 `Real Control` 输出的 `Pos` 做差，形成**位置误差**。
- 位置误差分两路：
  - 一路直接进入 `状态汇总`
  - 一路经过 `du/dt` 后进入 `状态汇总`
- `Angle Ref.` 与 `Real Control` 输出的 `Angle` 做差，形成**角度误差**。
- 角度误差分两路：
  - 一路经过 `-pi~pi` 后进入 `状态汇总`
  - 一路经过 `du/dt` 后进入 `状态汇总`
- `状态汇总` 的四路信号进入 `LQR Controller`
- `LQR Controller` 输出与 `Sine Wave` 相加后送入 `Real Control`
- `Real Control` 输出 `Pos`、`Angle`，一方面反馈，另一方面送入 `Scope1`

---

## 2. 位置误差支路

```text
Pos Ref.(0.0) ──► [Σ + -] ◄── Pos
                     │
                     ├──► 直接送“状态汇总”
                     └──► du/dt ──► “状态汇总”
```

### 简单解释
- 位置参考和位置反馈作差。
- 位置误差本身及其微分共同送入控制器前的状态汇总。

---

## 3. 角度误差支路

```text
Angle Ref.(pi) ──► [Σ + -] ◄── Angle
                       │
                       ├──► [-pi~pi] ──► “状态汇总”
                       └──► du/dt ─────► “状态汇总”
```

### 简单解释
- 角度参考和角度反馈作差。
- 一路经过 `-pi~pi`，一路经过 `du/dt`，两路都送入状态汇总。

---

## 4. LQR Controller 子系统

```text
In1 (All state) ──► Matrix Gain K ──► Out1
                    u = K*x
```

### 简单解释
- 输入是“状态汇总”后的多通道信号。
- 内部核心是矩阵增益块。
- 输出为控制量。

### 参数窗口中可见的 4 个参数
```text
Kx   = -31.623
Kx'  = -20.151
Ka   = 72.718
Ka'  = 13.155
```

---

## 5. `Real Control / Pendulum` 外层结构

```text
Acc ──► Sign ──► Gain(1.5) ───────┐
                                  ├──► Switch1 / Switch2 ──► Pendulum
Acc ──► Saturation ──► |u| ───────┘

Constant(0)  ─────────────────────► Switch1
Constant1(10) ────────────────────► Switch2

Pendulum ──► Pos
         └──► Angle

Angle 与 Constant2(pi) 进入求和；
之后还可见一个 [-pi~pi] 模块。
```

### 简单解释
- 这一层主要是输入整形/切换/接口层。
- 输入是 `Acc`，中间经过若干预处理和开关。
- `Pendulum` 输出 `Pos`、`Angle`。

> 注：由于原图拍摄角度较大，`Switch1 / Switch2` 的判定条件看不清，这里只按结构整理。

---

## 6. `Real Control / Pendulum` 内层接口结构

```mermaid
flowchart LR
    ACC["Acc"]

    SIGN["Sign"]
    GAIN15["Gain<br/>1.5"]
    SAT["Saturation"]

    C0["Constant<br/>0"]
    C10["Constant1<br/>10"]
    CPI["Constant2<br/>pi"]

    SW1["Switch1"]
    SW2["Switch2"]

    PEND["Pendulum"]

    POS["Pos"]
    ANG["Angle"]

    SUMANG["求和<br/>+ -"]
    WRAP["-pi ~ pi"]
    ABSANG["|u|"]

    ACC --> SIGN --> GAIN15 --> SW1
    C0 --> SW1

    ACC --> SAT --> SW2
    C10 --> SW2

    SW1 --> PEND
    SW2 --> PEND

    PEND --> POS
    PEND --> ANG

    CPI --> SUMANG
    ANG --> SUMANG
    SUMANG --> WRAP --> ABSANG --> SW2► Angle Encoder ──► Angle
```

### 简单解释
- 左边是写入对象/硬件接口。
- 右边是读取对象/硬件反馈接口。
- 输出仍然是 `Pos` 与 `Angle`。

---

## 7. 最简总结

原图的核心闭环关系可以简化为：

```text
Pos Ref, Angle Ref
   ↓
误差生成（位置、角度）
   ↓
原误差 + 微分 / 角度处理
   ↓
状态汇总
   ↓
LQR Controller
   ↓
与 Sine Wave 叠加
   ↓
Real Control
   ↓
Pos, Angle 反馈
```
