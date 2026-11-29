# 弹片按键参数推导（负责人 2026-11-29 决定）

负责人原话："没有实测值，请你推理出一个合适的值（结合实际以及适应我们需要的仿真任务的按钮行为）"。

因此下面每个形状参数都标为"建模选择（负责人 2026-11-29）"，并写明取值所在的范围和理由。数值登记在 `references/full_controls.json` 的 `snap_switch_model`（Parameter/Evidence 格式），触点曲线登记在 `signal_policy.contact_closure.curves`。触点规则不变：`r_on` 是加载下降段的中点 (u_p + u_v)/2，负责人已定为最终规则。

本记录只登记参数，不改变当前按键动力学：
- 生产中的线性驱动（`control_groups.*.reference_force_n`）不变；
- 摇杆按下的 `click_*` 不变；
- 原生弹片模型是 PRODUCTIZATION_PLAN 第 4 项，尚未实现。

## 机构分组（来源：FCC C3K1708 内部照片、iFixit 1708 拆解）

| 分组 | 通道/关节 | 机构 | 置信度 |
|---|---|---|---|
| 硅胶圆顶 `rubber_dome_v1` | A、B、X、Y、View、Menu、Xbox | 同一块硅胶键盘压在镀金叉指焊盘上 | 高 |
| 轻触开关 `tact_switch_v1` | LB、RB、Pair | 侧向按压的轻触开关 | 中高 |
| 十字键圆顶 `dpad_metal_dome_v1` | 十字键四个方向 | 白色薄膜下四个圆顶；"金属"只有社区帖子（一条标为 1697）和零售描述支持 | 中 |
| 不用弹片模型 | L3、R3 | 摇杆模块内的按压开关 | 负责人 2026-11-29 决定"保持线性模型"：沿用 2026-11-05 的预压线性驱动；`r_on` 0.55 沿用占位曲线中点，是建模选择 |

## 形状参数（u = q/T，力以 Fp 为单位）

| 参数 | 硅胶圆顶 | 轻触 | 十字键 | 取值范围与理由 |
|---|---|---|---|---|
| u_p 峰值位置 | 0.35 | 0.35 | 0.40 | 硅胶：键盘圆顶实测在总行程的 0.13–0.35（Lee 等 2009，图 1）；厂商示意图 S1/S2 约 0.5，按 u_v=0.75 折算约 0.38。金属：专利例子峰值约在接触行程的 0.55，折算约 0.41。轻触：无资料，沿用硅胶值。 |
| u_v 谷值位置 | 0.75 | 0.75 | 0.75 | 真实接触在谷值、接触行程末端附近；接触后到硬止挡的过行程没有公开数据。取 0.25 T 过行程，使 `r_on` 留在行程中部（负责人：不能按到底才接通），并为按下分支的陡升留出空间。 |
| r_on | **0.55** | **0.55** | **0.575** | 由 (u_p+u_v)/2 算出。 |
| u_r 释放位置 | 0.70 | 0.70 | 0.70 | 真实回程最低点在接触行程 S2 附近（Diamond 图 3、N&H 第 19 页），金属圆顶的回弹也在接点附近。放在 `r_on` 之上，至少留 0.125 T。 |
| u_a 卸载汇合点 | 0.25 | 0.25 | 0.25 | 只用于评分时的连续参考曲线。厂商回程曲线峰值低于按压峰值、位置在 S1 附近；取在 u_p 以下，使卸载段为负刚度（f_H(u_a) 为 0.80 或 0.74，大于 f_rel）。 |
| f_v 谷值力 | 0.50 | 0.50 | 0.55 | 硅胶：snap ratio 40–60 %，即 0.40–0.60，取中值（Diamond 第 7–8 页、Nelson-Miller，已核对原文）。轻触：ALPS click ratio 53±10 %，即 0.37–0.57。金属：专利例子 0.51–0.59。 |
| f_rel 释放力 | 0.35 | 0.35 | 0.35 | 硅胶：比例规则在 125–150 g 峰值下给 0.20–0.28；厂商的绝对防粘规则"回弹力约 30–35 g"在本手柄 88 g 峰值下给 0.34–0.40。取下端 0.35（约 31 g），也在轻触（≥0.26）和金属（0.25–0.41）的范围内。 |
| f0 预压 | 0.30 | 0.30 | 0.30 | 自由状态的圆顶约为 0；装配后的预压没有资料。仿真需要明确的预压，使松开的键帽贴住上止挡、不受接触噪声影响。沿用协议 v3 验证过的值。 |
| 按下分支斜率 s_L，f_L(1) | 3.0、1.25 | 3.0、1.25 | 4.0、1.55 | 由上面各值算出。接触后陡升；正常按压力不超过 f_L(1)·Fp 时，键不会压到硬止挡。 |

**关键结构：u_p < r_on < u_r < u_v。**
- 稳定静止位置只有释放分支 [0, u_p) 和按下分支 [u_r, 1]。
- (u_p, u_r) 区间里没有稳定静止点，而 `r_on` 在这个区间里，所以触点阈值只在翻转时被穿过：按下时从 u_p 向 u_v 翻转，松开时从 u_r 回到释放分支。
- 占位曲线的 u_r 是 0.30，小于 u_p 0.45，按下分支又平缓，按住约 0.46 Fp 时键会刚好停在 `r_on`。
- L3/R3 是没有翻转的线性模型，按住接近阈值的力时可能停在 `r_on`，见 `docs/full_controls.md`。

## 峰值力 Fp

| 控件 | Fp | 来源与适用性 |
|---|---|---|
| A/B/X/Y | 0.867 N（88.4 gF ±4.7） | x360ce 表 "Max Pre-Actuation GRAM FORCE"，行 "Microsoft Xbox One"，列 "Action B."，2026-11-29 读原始 HTML 表头核对。 |
| View/Menu/Xbox | 0.867 N | 与 ABXY 同一块硅胶键盘，没有测量；在厂商 80–150 g 窗口内。 |
| LB/RB | 2.18 N（222.2 gF ±10.0） | 同一条 x360ce 记录的 "Bumper B."。 |
| Pair | 1.6 N | 轻触开关，没有测量；在轻触 0.98–3.8 N 范围内。Pair 是物理事件，不是游戏通道。 |
| 十字键 | 0.0144 N·m（1.44 N × 0.01 m） | 同一条 x360ce 记录的 "POV B." 147.2 gF ±3.2。x360ce 没有说明测量点在摇板上的位置；0.01 m 杠杆是原型的约定。 |
| L3/R3 | 7.4 N（负责人值，不变） | ALPS RKJXV122400R 规格 7.4±3 N。x360ce "Stick B." 841.7 gF 只作旁证。 |

**来源更正：**
- 以前的记录（冻结的 `experiments/common/snap_prototype/protocol.json` 的 evidence_note）写的是"多型号 Xbox One 组平均值"。
- 实际情况：这些数来自 x360ce 的一台设备，记录名为 "Microsoft Xbox One"。它列出 USB-C 和 Share 键，所以很可能是 1914（2020 年的 Xbox Wireless Controller），不是 1708。
- 测量的量是"输入变化前的最大力"（预触发峰值），不是接点闭合时的力。
- 不确定度用厂商公差带表示（不是概率）：硅胶 ±10 g 到 ±25 %，轻触 ±12–33 %，金属圆顶 ±30 g。1914 到 1708 的迁移误差没有量化。

## 只记录、不改规则的观察

- 厂商资料里，硅胶和圆顶开关在下降后的谷值附近闭合（Diamond 图 3 的 S2"接触行程"）。本项目按负责人规则在下降段中点闭合。
- x360ce 那台设备的数字键，触发距离都等于总行程，即在行程末端才登记输入：
  - Action 0.96/0.96 mm；
  - Bumper 0.31/0.32 mm；
  - POV 0.73/0.73 mm；
  - Stick 0.66/0.67 mm。
- 本模型的行程 T 来自 1708 几何，其中面键是负责人用卡尺测的组平均值：A 为 1.22 mm，LB 为 2.23 mm。它与 x360ce 设备（很可能是 1914）的行程不同，x360ce 的测量点也不清楚。T 不变。

## 按算术检查的仿真性质（正式验证在第 2 步）

- **翻转时间**：从 u_p 到 u_v，按惯性估计 sqrt(2·Δu·T·m/ΔF)，忽略阻尼，偏保守：
  - A 约 0.8 ms；
  - Guide 约 0.5 ms；
  - LB 约 1.45 ms。

  1 ms 下最多 2 步，4 ms 下 1 步，都在 K2 的 5 步以内。
- **`r_on` 两侧的静止间隙**（下方/上方）：

  | 控件 | 下方 | 上方 |
  |---|---|---|
  | A | 244 µm | 183 µm |
  | Guide | 145 µm | 109 µm |
  | LB | 446 µm | 334 µm |
  | 十字键（10 mm 处） | 305 µm | 218 µm |

- **离底部的余量**：`r_on` 离底部 0.45 T，十字键为 0.425 T。
- **力滞回**：按下需要 1.0 Fp，降到 0.35 Fp 时松开。

## 资料来源（2026-11-29 访问）

- FCC ID C3K1708 内部照片：https://fccid.io/C3K1708
- iFixit 1708 按键更换指南：https://www.ifixit.com/Guide/Xbox+One+Wireless+Controller+Model+1708+Button+Replacement/98312
- x360ce 手柄对比表：https://www.x360ce.com/Controllers
- Diamond Electronics, Rubber Keypad Design Guide 2025：https://www.diamondhmi.co.uk/wp-content/uploads/2025/10/Rubber-keypad-design-guide-2025.pdf
- Nelson-Miller, snap ratio：https://nelson-miller.com/what-is-snap-ratio-in-silicone-rubber-keypads
- N&H Technology, Design Guide Silicone Rubber Keypads：https://www.nh-technology.de/download/Design-Guide-Silicone-Rubber-Keypad.pdf
- Lee 等, J. Electromyogr. Kinesiol. 19 (2009) 810–820, doi:10.1016/j.jelekin.2008.03.011
- ALPS 轻触开关规格 SKTRAAE010：https://atta.szlcsc.com/upload/public/pdf/source/20210810/E9D668B3CD873EF2E1D697CD6499F0D8.pdf
- Nicomatic 圆顶规格：https://configurator.nicomatic.com/sites/default/files/library/2025-03/Switch%27Air%20domes%20datasheet.pdf
- US 7,378,609 B1（金属圆顶 snap ratio）：https://patents.google.com/patent/US7378609B1/en
