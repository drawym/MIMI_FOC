# FOC_Model 生成代码说明（Simulink → C 逐段对照）

> 文件：`user/foc/FOC_Model.c`（710 行） + `FOC_Model.h`（371 行）
> 来源：`speedloop.slx` 的 `FOC_Model` 子系统，Simulink Coder / ert.tlc 生成
> 配置：Solver 定步长 1e-4；CodeReplacementLibrary = None（不依赖 CMSIS-DSP）；单精度 `real32_T`
> **本文件不要手改**——改算法回 Simulink，改参数优先改结构体初值

---

## 一、对外接口（只有 3 个函数 + 4 个全局对象）

```c
void FOC_Model_initialize(void);   /* 上电调一次 */
void FOC_Model_step(void);         /* 每 100µs 调一次（10kHz），不能更慢 */
extern ExtU rtU;                   /* 输入 */
extern ExtY rtY;                   /* 输出 */
extern DW   rtDW;                  /* 内部状态（想强制状态机/清积分时可直接改） */
extern RT_MODEL *const rtM;        /* 调度信息（用户一般不用碰） */
```

### 1.1 输入 `ExtU rtU`

| 字段 | 类型 | 单位 | 含义 | 硬件来源 |
|---|---|---|---|---|
| `ia` `ib` `ic` | real32 | **A** | 三相电流（正=流出桥臂） | `curr_adc_get_amp()×0.001` |
| `v_bus` | real32 | V | 母线电压，用于电压归一化 | 12.0f |
| `Motor_OnOff` | real32 | 0/1 | 使能。模型判 `== 1.0F`（必须精确 1.0） | 运行标志 |
| `SpeedRef` | real32 | **rpm** | 目标机械转速 | 60.0f |
| `Encoder_Theta` | real32 | **rad** | 电角度 0~2π（转子 d 轴） | `as5600_get_theta_e()` |
| `SpeedFd_in` | real32 | **rpm** | 速度反馈（外部给，模型不再自己差分） | `as5600_get_speed_rpm()` |

### 1.2 输出 `ExtY rtY`

| 字段 | 类型 | 单位 | 含义 |
|---|---|---|---|
| `tABC[3]` | real32 | **计数** | 三相比较值。公式 `tABC = (0.5 − v_phase/v_bus) × 14400`，即 **7200 = 50% 占空比**，14400 = 一个 PWM 周期 |

> ⚠ 14400 是模型里 `PWM_HalfPeriod` 参数写死的（对应 TMR1 ARR=14399）。换 PWM 频率要同步改这里，否则占空比整体缩放。

---

## 二、内部状态 `DW rtDW`（调试时常用的几个）

| 字段 | 作用 |
|---|---|
| `is_active_c3_FOC_Model` | 状态机是否已激活（0/1） |
| `is_c3_FOC_Model` | 当前状态：`1=AlignStage`、`2=IDLE`、`3=RunStage` |
| `temporalCounter_i1` | 对齐计时（用于 2000 拍后自动进 Run） |
| `Integrator_DSTATE_b` / `_h` | id / iq / 速度环的积分器状态 |
| `SpeedReset` | 速度环积分复位信号（1=在 RunStage） |
| `Merge` `Merge1` `Merge2` | 当前拍实际使用的 θe / iq_ref / id_ref |

---

## 三、参数结构体（调参就改这三处，在 FOC_Model.c 顶部）

```c
CurrKPKI_type CurrKPKI = { 2040.0F, 0.688F };      /* CurrKi, CurrKp  电流环 */
motor_type    motor    = { 7.0F };                  /* Pn 极对数 */
spd_kpki_type spd_kpki = { 0.00208F, 0.00026F };    /* spd_ki, spd_kp 速度环 */
```

| 参数 | 值 | 单位 | 物理意义 | 改了会怎样 |
|---|---|---|---|---|
| `CurrKp` | 0.688 | V/A | = L·ω_ci（带宽 122Hz） | 变大→电流环快、噪声大；过大失稳 |
| `CurrKi` | 2040 | V/(A·s) | = Kp·R/L（零极点对消） | 与 Kp 成比例改才能保持带宽 |
| `spd_kp` | 2.6e-4 | A/rpm | 速度环带宽 | 变大→跟随快、易振荡 |
| `spd_ki` | 2.08e-3 | A/(rpm·s) | 零点位置（8 rad/s） | 变大→消差快、超调大 |
| `Pn` | 7 | 对 | 极对数 | 填错→电角度错、不转 |

> 这些结构体是**全局非 const**，可以在运行时直接改（在线调参），改完下一拍生效。

---

## 四、执行节拍：为什么必须 10kHz 调用

`step()` 一进来先做**软件分频**：

```c
rtM->Timing.TaskCounters.TID[1]++;          /* 基数 0~9 循环 */
if (TID[1] > 9) TID[1] = 0;
...
if (TID[1] == 0) { /* 速度环：每 10 次执行一次 = 1kHz */ }
```

- 电流环（Clarke/Park/PI/SVPWM）：**每次调用都跑** → 你的调用频率就是电流环频率
- 速度环：**每 10 次跑一次** → 只要 step 是 10kHz，速度环自然 1kHz，与仿真一致

**如果调用频率不是 10kHz，速度环频率就跟着错**，spd_kp/spd_ki 的整定值全部失效。

---

## 五、`FOC_Model_step()` 内部执行顺序（按代码顺序）

### ① 速度环（1kHz，行 149~330）

```c
err     = rtU.SpeedRef − rtU.SpeedFd_in;              // rpm
Integ   = 0.001·ELAPS_T·(spd_ki·err_prev) + Integ_state;
iq_ref  = spd_kp·err + Integ;                          // A
iq_ref  = sat(iq_ref, ±2.0);                           // 电流限幅
```

- `ELAPS_T` 是"距上次速度环执行的 tick 数"，正常恒为 1
- 带抗饱和（clamping）：输出饱和时停止积分
- Chart 在 RunStage 时把 `SpeedReset=1`，积分器只在**进入 RunStage 的那一拍**清一次

### ② 状态机 + 参考值选择（行 333~456）

| 状态 | `theta_fd` | `iq_ref` | `id_ref` | 说明 |
|---|---|---|---|---|
| IDLE(1) | 0 | 0 | 0 | 停机，输出零 |
| Align(2) | 0 | 0 | **2.0A** | 锁轴对齐（电流打在 d 轴 0°） |
| Run(3) | **`Encoder_Theta`** | 速度环输出 | 0 | 正常 FOC |

> 我们的移植里 `foc_speed_start()` 直接把状态置为 Run(3)，跳过 Align —— 因为有绝对编码器不需要锁轴。

### ③ Clarke（行 469~476）

```c
i_alpha = (2/3)·ia − (1/3)·(ib + ic);
i_beta  = (ib − ic)/√3;
```

### ④ Park（行 458~487）

```c
id =  i_alpha·cosθ + i_beta·sinθ;
iq = −i_alpha·sinθ + i_beta·cosθ;
```

### ⑤ 双电流 PI（行 494~529）

```c
vd_raw = CurrKp·(0 − id) + Id_state ;   vd = sat(vd_raw, ±6.2354V)
vq_raw = CurrKp·(iq_ref − iq) + Iq_state; vq = sat(vq_raw, ±6.2354V)
```

> 6.2354V = 12×0.9/√3，SVPWM 线性区相电压峰值。**超过这个值就是过调制**，所以限幅必须等于它。

### ⑥ AntiPark → SVPWM（行 543~545，函数在行 89）

```c
v_alpha = vd·cosθ − vq·sinθ;
v_beta  = vd·sinθ + vq·cosθ;
/* SVPWM：反 Clarke 得三相电压，加共模（min+max 注入）提高电压利用率 */
tABC[i] = ( 0.5 − v_phase/v_bus ) × 14400;
```

### ⑦ 积分器更新 + 抗饱和（行 549~660）

用 DeadZone 实现 clamping 抗饱和：输出已饱和时，把超出部分从积分输入里扣掉，避免积分继续累积（windup）。

---

## 六、与 Simulink 模型的对应关系

| Simulink 模块 | 生成代码位置 | 备注 |
|---|---|---|
| `FOC_Model/SpeedRef` 等 7 个 Inport | `ExtU` | 见第一节表格 |
| `speedloop/PID Controller3` | 行 166~330 | 速度环 PI + 限幅 |
| `currloop/Chart` | 行 333~375 | 状态机 |
| `currloop/Switch Case` + If Action | 行 380~456 | 按状态选 θ/id/iq |
| `currloop/Clark` | 行 469~476 | |
| `currloop/Park` | 行 458~487 | 用 `cosf/sinf` |
| `currloop/idq_Controller/PID Controller1/2` | 行 494~529 | d/q 两路 PI |
| `currloop/AntiPark` | 行 543 | |
| `currloop/SVPWM` | 行 89~130 | min-max 注入 + 占空比换算 |
| 顶层 `tABC` Outport | `rtY.tABC` | |

---

## 七、三个必须记住的坑

1. **单位**：电流是 A（不是 mA）、角度是 rad（不是码值）、速度是 rpm（不是 rad/s）。
   任何一项错 1000 倍/57 倍，现象都是"电流猛冲、电机不转"。
2. **调用频率**：必须 10kHz。速度环靠计数 10 次实现 1kHz，节奏错了整定就废了。
3. **`Motor_OnOff` 必须精确 1.0F**：模型里是 `== 1.0F` 判断，给 0.99 会被当成停机。

---

## 八、常见改动指引

| 想做的事 | 改哪里 |
|---|---|
| 调速度环带宽 | `spd_kpki.spd_kp`，同时按比例改 `spd_ki`（保持零点 8 rad/s） |
| 调电流环带宽 | `CurrKPKI.CurrKp`，同时 `CurrKi = Kp·R/L`（R/L=2833） |
| 改最大电流 | 速度环的 ±2.0F 饱和值（行 186 附近） |
| 改电压上限 | 两处 ±6.2354F（id 与 iq 的 Saturation） |
| 换 PWM 频率 | 模型里 `PWM_HalfPeriod` 重新生成代码（不要手改常数） |
| 跳过对齐 | 置 `rtDW.is_active_c3_FOC_Model=1; rtDW.is_c3_FOC_Model=3;` |
| 改极对数 | `motor.Pn` |
