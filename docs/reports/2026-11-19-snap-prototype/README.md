# 数字触点按钮"带记忆的双分支翻转模型"原型验证（2026-11-19）

协议在首次运行前登记（提交 `ff91562`，[PROTOCOL.md](PROTOCOL.md)，`experiments/common/snap_prototype/protocol.json`），判据未改动。全部参数是占位值，**无 1708 证据**；本报告只是数值原型结论，不是硬件标定、接触物理交付或 RL 结果。

## 结论先行

1. **双分支 + 继电器记忆这一降阶模型本身在两个引擎里都成立。** 只要外载随隐式求解一起进入（MuJoCo 的 `qfrc_applied`、SAPIEN 诊断组 `implicit_load`），四个按键在 1 ms 和 4 ms 下 K1–K4、K6 全部通过：分支 RMS ≤ 0.15% Fp，翻转 ≤ 1 步，释放力为释放阈值的 0.98–1.00，扰动下切换次数正好等于有意按下/松开的次数，无振幅增长、无能量增加。引擎原生隐式线性 drive／弹簧按步切换刚度与目标即可表达两条分支，两个后端都**能**表达双分支，不触发"无法表达"的停止条件。
2. **登记的结论是两个后端都为 NO-GO**，原因是各自的一个引擎层问题，而不是翻转模型：
   - **SAPIEN a3**：PhysX TGS 把整帧外力（qf 或点力）在帧首一次性变成速度增量（A 键 1 ms 时约 1.8 m/s），drive 只在其后的位置迭代子步里隐式作用。对 0.2–1.3 g 的键帽，这使静平衡、峰值、释放力和能量都错位（K1 最高 104% Fp，能量残差最高 318% Fp·T）。我用一个只含"帧首冲量 + 子步隐式 drive"的一维映射复现了 1 ms 下全部直线键的中行程实测平衡（差 < 1e-6 T），机理确认。D-pad 1 ms 另有未解释的差值（0.055 T、0.18 T）。官方的 `eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS` 在 a3 的 Python 接口中未暴露。真实接触路径（运动学球探头）下 A、LB 的 K1/K5 通过；但 A、Guide、D-pad 在 1 ms 下，以及 Guide、D-pad 斜坡在 4 ms 下，能量残差为 2.1–5.3% Fp·T，略超 2% 判据；Guide 1 ms 的 K1 为 7.7%；D-pad 超程 2.6–5.7% T（推测是探头路径几何问题，见第 4 节）。
   - **MuJoCo 3.16.0 fork**：K1–K4、K6 全部通过，**唯一失败是 K5 超程**：这些按键关节在已构建模型中没有覆盖限位参数，继承原生软限位 solref 0.02 s，点力工况超程 159–303% T，连 0.3 Fp 预压在静止时都越过上止挡约 0.17 T。换成项目已批准的硬限位响应（诊断组 `click_limit`）后仍超程 32–101% T：fork 的限位只在步首坐标越界时激活，翻转那一步按键会整步飞过止挡。
3. **对原生实现的建议**（第 6 节）：值得做原生实现，但要连同两项引擎能力一起做，并重新验收：SAPIEN a4 需要"外力随 TGS 迭代施加"（或等价的隐式载荷通路）；MuJoCo fork 需要预测式（按 q + h·v）激活的硬限位，或更细的物理步，单换限位参数不够。翻转模型本身应写成"按状态切换原生隐式 drive／弹簧的参数"，**不要**写成每步显式施力。
4. 参考解收敛（关键门槛）通过：h = 1.25 µs，184 组对比全部满足判据，最大位置差 0.00128 T（第 3 节）。

## 1. 模型、参数与分组

- 降阶模型：状态 z（0 未按下 / 1 按下）；q ≥ 峰值位置 0.45T 时 0→1，q ≤ 释放位置 0.30T 时 1→0；每步开始按上一步末 q 判断。分支 H：f = 0.30 + (0.70/0.45)u；分支 L：f = 0.50 + (0.15/0.35)(u − 0.65)。每条分支由引擎原生隐式线性 drive（SAPIEN，force 模式）或关节被动弹簧（MuJoCo，`jnt_stiffness` + `qpos_spring`，fork 的 `discrete` 积分器把正刚度计入隐式矩阵）实现。触底交给原生限位。
- 参考解：加载、卸载两条连续曲线（各含余弦负斜率段），在两曲线重合处切换记忆，力连续；非弹性硬止挡，步内事件定位；RK4。另有降阶模型的细步长解，用来区分"模型降阶误差"和"引擎离散误差"。
- 质量与阻尼取已构建 URDF：A 0.2847 g、Guide 0.200 g、LB 1.285 g、D-pad 绕轴惯量 4.582e-8 kg·m²；不加 armature，重力关闭。
- 分组：SAPIEN `main`（默认 CFM 0.025）、`cfm0`（诊断适配器把按键连杆 CFM 置 0），以及登记后追加、只作诊断的 `implicit_load`、`implicit_load_cfm0`（载荷并入 drive 目标 q* + P/k，不是用户载荷通路）；MuJoCo `discrete` 主组，以及登记后追加的 `click_limit` 诊断组（见第 5 节）。追加的诊断组不改变判据，也不改变登记结论。

## 2. 通过/失败总表（单点力工况，原始 q）

每格给出判定和实测值。K1 取 C1 斜坡的 H/L 分支 RMS（% Fp）；K2 为各适用工况中力超过峰值后到达谷值位置的最大步数和翻转区内最长停留步数（"no snap"表示该工况在超过峰值后从未到达谷值位置）；K3 为 C1 释放力（以释放力 Fr 为单位，合格带 0.95–1.05）和 4 个保持状态；K4 为 12 个扰动工况中计数符合预期的个数；K5 为全部工况最大超程（% T）和最多反弹次数；K6 为有限性、10 s 保持振幅增长和能量残差最大值（% Fp·T）。每格汇总 23 个工况。

| Backend / group | dt ms | Button | K1 branch RMS %Fp (<=5) | K2 snap steps (<=5) / rest (<=2) | K3 hysteresis | K4 no chatter | K5 overtravel %T (<=1) / rebounds | K6 finite / growth / energy residual %FpT (<=2) | cases |
|---|---|---|---|---|---|---|---|---|---|
| SAPIEN main | 1 | A | FAIL H 31.4 / L 4.56 | FAIL N 746 (5 no snap), rest 1 | FAIL rel 1.095 Fr, holds 3/4 | FAIL 4/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 0.333), R 26.4%FpT | 23 |
| SAPIEN main | 1 | Guide | FAIL H 76.2 / L 75.6 | FAIL N 1011 (5 no snap), rest 1 | FAIL rel 1.27 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 0.996), R 318%FpT | 23 |
| SAPIEN main | 1 | LB | FAIL H 7.36 / L 1.42 | FAIL N 164 (5 no snap), rest 1 | FAIL rel 1.027 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 0.00071), R 6.28%FpT | 23 |
| SAPIEN main | 1 | Dpad_up | PASS H 4.74 / L 2.58 | PASS N 0, rest 0 | FAIL rel 1.065 Fr, holds 4/4 | PASS 12/12 cases | PASS 9.8e-06%T, reb 0 | FAIL fin Y, growth ok (max 1), R 14.1%FpT | 23 |
| SAPIEN main | 4 | A | FAIL H 82.5 / L 80 | FAIL N 210 (5 no snap), rest 1 | FAIL rel 1.707 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 0), R 51.8%FpT | 23 |
| SAPIEN main | 4 | Guide | FAIL H 87 / L 83.9 | FAIL N 185 (5 no snap), rest 1 | FAIL rel 1.676 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 1), R 25.1%FpT | 23 |
| SAPIEN main | 4 | LB | FAIL H 66 / L 14.5 | FAIL N 154 (5 no snap), rest 1 | FAIL rel 1.623 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max n/a), R 72.3%FpT | 23 |
| SAPIEN main | 4 | Dpad_up | FAIL H 97.4 / L 9.12 | FAIL N 248 (5 no snap), rest 1 | FAIL rel 1.509 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0.000559%T, reb 0 | FAIL fin Y, growth ok (max 1), R 57.8%FpT | 23 |
| SAPIEN cfm0 | 1 | A | FAIL H 31.4 / L 4.57 | FAIL N 746 (5 no snap), rest 1 | FAIL rel 1.095 Fr, holds 3/4 | FAIL 4/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 0.00185), R 25.1%FpT | 23 |
| SAPIEN cfm0 | 1 | Guide | FAIL H 50.4 / L 11 | FAIL N 438 (5 no snap), rest 1 | FAIL rel 1.27 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 1), R 58.9%FpT | 23 |
| SAPIEN cfm0 | 1 | LB | FAIL H 7.36 / L 1.42 | FAIL N 164 (5 no snap), rest 1 | FAIL rel 1.027 Fr, holds 3/4 | FAIL 8/12 cases | PASS 1.01e-06%T, reb 0 | FAIL fin Y, growth ok (max 0.00071), R 6.47%FpT | 23 |
| SAPIEN cfm0 | 1 | Dpad_up | PASS H 4.95 / L 2.58 | PASS N 0, rest 0 | FAIL rel 1.065 Fr, holds 4/4 | PASS 12/12 cases | PASS 8.77e-06%T, reb 0 | FAIL fin Y, growth ok (max 0), R 13.5%FpT | 23 |
| SAPIEN cfm0 | 4 | A | FAIL H 94.9 / L 12.7 | FAIL N 245 (5 no snap), rest 1 | FAIL rel 1.745 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 1), R 51.4%FpT | 23 |
| SAPIEN cfm0 | 4 | Guide | FAIL H 104 / L 12.9 | FAIL N 272 (5 no snap), rest 1 | FAIL rel 1.768 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0%T, reb 0 | FAIL fin Y, growth ok (max 1), R 67.5%FpT | 23 |
| SAPIEN cfm0 | 4 | LB | FAIL H 68.4 / L 14.9 | FAIL N 160 (5 no snap), rest 1 | FAIL rel 1.63 Fr, holds 3/4 | FAIL 8/12 cases | PASS 1.01e-06%T, reb 0 | FAIL fin Y, growth ok (max 1), R 77.5%FpT | 23 |
| SAPIEN cfm0 | 4 | Dpad_up | FAIL H 99.2 / L 9.12 | FAIL N 248 (5 no snap), rest 1 | FAIL rel 1.509 Fr, holds 3/4 | FAIL 8/12 cases | PASS 0.000551%T, reb 0 | FAIL fin Y, growth ok (max 1), R 63.2%FpT | 23 |
| SAPIEN implicit_load（诊断） | 1 | A | PASS H 0.0239 / L 0.0123 | PASS N 0, rest 0 | PASS rel 0.9981 Fr, holds 4/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0.00185), R 0.00024%FpT | 23 |
| SAPIEN implicit_load（诊断） | 1 | Guide | PASS H 0.0231 / L 0.0197 | PASS N 0, rest 0 | PASS rel 0.9981 Fr, holds 4/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0.000719), R 0.0005%FpT | 23 |
| SAPIEN implicit_load（诊断） | 1 | LB | PASS H 0.0252 / L 0.0138 | PASS N 0, rest 0 | PASS rel 0.9981 Fr, holds 4/4 | PASS 12/12 cases | PASS 1.01e-06%T, reb 0 | PASS fin Y, growth ok (max 0), R 8.16e-05%FpT | 23 |
| SAPIEN implicit_load（诊断） | 1 | Dpad_up | PASS H 0.0181 / L 0.00983 | PASS N 0, rest 0 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | PASS 8.54e-06%T, reb 0 | PASS fin Y, growth ok (max 0), R -1.25e-07%FpT | 23 |
| SAPIEN implicit_load（诊断） | 4 | A | PASS H 0.0181 / L 0.0878 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 6.42e-15%FpT | 23 |
| SAPIEN implicit_load（诊断） | 4 | Guide | PASS H 0.0331 / L 0.147 | PASS N 1, rest 1 | PASS rel 0.9829 Fr, holds 4/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0.000549), R 1.54e-13%FpT | 23 |
| SAPIEN implicit_load（诊断） | 4 | LB | PASS H 0.107 / L 0.113 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | PASS 1.01e-06%T, reb 0 | PASS fin Y, growth ok (max 0), R 5.62e-16%FpT | 23 |
| SAPIEN implicit_load（诊断） | 4 | Dpad_up | PASS H 0.106 / L 0.0742 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | PASS 2.56e-05%T, reb 0 | PASS fin Y, growth ok (max 0), R -1.3e-07%FpT | 23 |
| SAPIEN implicit_load_cfm0（诊断） | 1 | A | PASS H 0.0239 / L 0.0123 | PASS N 0, rest 0 | PASS rel 0.9981 Fr, holds 4/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0.00185), R 0%FpT | 23 |
| SAPIEN implicit_load_cfm0（诊断） | 1 | Guide | PASS H 0.0231 / L 0.0197 | PASS N 0, rest 0 | PASS rel 0.9981 Fr, holds 4/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0.000719), R 1.24e-08%FpT | 23 |
| SAPIEN implicit_load_cfm0（诊断） | 1 | LB | PASS H 0.0252 / L 0.0138 | PASS N 0, rest 0 | PASS rel 0.9981 Fr, holds 4/4 | PASS 12/12 cases | PASS 1.01e-06%T, reb 0 | PASS fin Y, growth ok (max 0), R 2.25e-08%FpT | 23 |
| SAPIEN implicit_load_cfm0（诊断） | 1 | Dpad_up | PASS H 0.0181 / L 0.00983 | PASS N 0, rest 0 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | PASS 8.54e-06%T, reb 0 | PASS fin Y, growth ok (max 0), R 2.06e-08%FpT | 23 |
| SAPIEN implicit_load_cfm0（诊断） | 4 | A | PASS H 0.0181 / L 0.0878 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0%FpT | 23 |
| SAPIEN implicit_load_cfm0（诊断） | 4 | Guide | PASS H 0.0331 / L 0.147 | PASS N 1, rest 1 | PASS rel 0.9829 Fr, holds 4/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0.000549), R 1.16e-08%FpT | 23 |
| SAPIEN implicit_load_cfm0（诊断） | 4 | LB | PASS H 0.107 / L 0.113 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | PASS 1.01e-06%T, reb 0 | PASS fin Y, growth ok (max 0), R 6.83e-09%FpT | 23 |
| SAPIEN implicit_load_cfm0（诊断） | 4 | Dpad_up | PASS H 0.106 / L 0.0742 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | PASS 1.71e-05%T, reb 0 | PASS fin Y, growth ok (max 0), R 0%FpT | 23 |
| MuJoCo 主组（discrete） | 1 | A | PASS H 0.00477 / L 0.0173 | PASS N 1, rest 1 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | FAIL 294%T, reb 0 | PASS fin Y, growth ok (max 6.43e-10), R 0%FpT | 23 |
| MuJoCo 主组（discrete） | 1 | Guide | PASS H 0.0026 / L 0.00944 | PASS N 1, rest 1 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | FAIL 303%T, reb 0 | PASS fin Y, growth ok (max 1.03e-09), R 0%FpT | 23 |
| MuJoCo 主组（discrete） | 1 | LB | PASS H 0.00446 / L 0.0162 | PASS N 1, rest 1 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | FAIL 273%T, reb 0 | PASS fin Y, growth ok (max 5.73e-10), R 0%FpT | 23 |
| MuJoCo 主组（discrete） | 1 | Dpad_up | PASS H 0.0109 / L 0.0396 | PASS N 1, rest 1 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | FAIL 286%T, reb 0 | PASS fin Y, growth ok (max 2.3e-12), R 0%FpT | 23 |
| MuJoCo 主组（discrete） | 4 | A | PASS H 0.00477 / L 0.0173 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | FAIL 166%T, reb 0 | PASS fin Y, growth ok (max 1.71e-10), R 0%FpT | 23 |
| MuJoCo 主组（discrete） | 4 | Guide | PASS H 0.0026 / L 0.00944 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | FAIL 171%T, reb 0 | PASS fin Y, growth ok (max 9.5e-11), R 0%FpT | 23 |
| MuJoCo 主组（discrete） | 4 | LB | PASS H 0.00446 / L 0.0162 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | FAIL 162%T, reb 0 | PASS fin Y, growth ok (max 2e-10), R 0%FpT | 23 |
| MuJoCo 主组（discrete） | 4 | Dpad_up | PASS H 0.0109 / L 0.0396 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | FAIL 159%T, reb 0 | PASS fin Y, growth ok (max 7.06e-13), R 0%FpT | 23 |
| MuJoCo click_limit（诊断） | 1 | A | PASS H 0.00477 / L 0.0173 | PASS N 1, rest 1 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | FAIL 36.3%T, reb 0 | PASS fin Y, growth ok (max 5.78e-08), R 1.68e-05%FpT | 23 |
| MuJoCo click_limit（诊断） | 1 | Guide | PASS H 0.0026 / L 0.00944 | PASS N 1, rest 1 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | FAIL 41.1%T, reb 0 | PASS fin Y, growth ok (max 2.99e-08), R 0.000148%FpT | 23 |
| MuJoCo click_limit（诊断） | 1 | LB | PASS H 0.00446 / L 0.0162 | PASS N 1, rest 1 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | FAIL 32%T, reb 0 | PASS fin Y, growth ok (max 1.09e-07), R 0%FpT | 23 |
| MuJoCo click_limit（诊断） | 1 | Dpad_up | PASS H 0.0109 / L 0.0396 | PASS N 1, rest 1 | PASS rel 0.9962 Fr, holds 4/4 | PASS 12/12 cases | FAIL 53.8%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.944%FpT | 23 |
| MuJoCo click_limit（诊断） | 4 | A | PASS H 0.00477 / L 0.0173 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | FAIL 92.1%T, reb 0 | PASS fin Y, growth ok (max 3.07e-08), R 0%FpT | 23 |
| MuJoCo click_limit（诊断） | 4 | Guide | PASS H 0.0026 / L 0.00944 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | FAIL 101%T, reb 0 | PASS fin Y, growth ok (max 2.44e-08), R 0.000124%FpT | 23 |
| MuJoCo click_limit（诊断） | 4 | LB | PASS H 0.00446 / L 0.0162 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | FAIL 77.8%T, reb 0 | PASS fin Y, growth ok (max 6.6e-08), R 0%FpT | 23 |
| MuJoCo click_limit（诊断） | 4 | Dpad_up | PASS H 0.0109 / L 0.0396 | PASS N 1, rest 1 | PASS rel 0.9905 Fr, holds 4/4 | PASS 12/12 cases | FAIL 79.7%T, reb 0 | PASS fin Y, growth ok (max 6.93e-13), R 0%FpT | 23 |
| 参考 连续曲线 | 0.00125（1.25 µs） | A | PASS H 0.00473 / L 0.0173 | N/A (fine step) | FAIL rel 0.9995 Fr, holds 3/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.00324%FpT | 23 |
| 参考 连续曲线 | 0.00125（1.25 µs） | Guide | PASS H 0.00256 / L 0.0094 | N/A (fine step) | FAIL rel 0.9997 Fr, holds 3/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.00422%FpT | 23 |
| 参考 连续曲线 | 0.00125（1.25 µs） | LB | PASS H 0.00442 / L 0.0167 | N/A (fine step) | FAIL rel 0.9995 Fr, holds 3/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.00106%FpT | 23 |
| 参考 连续曲线 | 0.00125（1.25 µs） | Dpad_up | PASS H 0.0109 / L 0.0395 | N/A (fine step) | FAIL rel 0.9989 Fr, holds 3/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.00459%FpT | 23 |
| 参考 降阶模型 | 0.00125（1.25 µs） | A | PASS H 0.00473 / L 0.0173 | N/A (fine step) | FAIL rel 0.9995 Fr, holds 3/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.00381%FpT | 23 |
| 参考 降阶模型 | 0.00125（1.25 µs） | Guide | PASS H 0.00256 / L 0.0094 | N/A (fine step) | FAIL rel 0.9997 Fr, holds 3/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.00507%FpT | 23 |
| 参考 降阶模型 | 0.00125（1.25 µs） | LB | PASS H 0.00442 / L 0.0167 | N/A (fine step) | FAIL rel 0.9995 Fr, holds 3/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.00122%FpT | 23 |
| 参考 降阶模型 | 0.00125（1.25 µs） | Dpad_up | PASS H 0.0109 / L 0.0395 | N/A (fine step) | FAIL rel 0.9989 Fr, holds 3/4 | PASS 12/12 cases | PASS 0%T, reb 0 | PASS fin Y, growth ok (max 0), R 0.00525%FpT | 23 |

### 探头工况（运动学球，半径 4 mm、7 mm；K1 只对斜坡适用）

| Backend / group | dt ms | Button | K1 probe ramp RMS %Fp | K5 overtravel %T | K6 energy residual %FpT | cases |
|---|---|---|---|---|---|---|
| SAPIEN main | 1 | A | PASS H 4.21 / L 1.88 | PASS 0%T, reb 0 | FAIL R 3.01%FpT | 4 |
| SAPIEN main | 1 | Guide | FAIL H 7.7 / L 2.95 | PASS 0%T, reb 0 | FAIL R 5.21%FpT | 4 |
| SAPIEN main | 1 | LB | PASS H 1.32 / L 0.556 | PASS 0%T, reb 0 | PASS R 0.916%FpT | 4 |
| SAPIEN main | 1 | Dpad_up | PASS H 4.61 / L 2.57 | FAIL 5.64%T, reb 0 | FAIL R 3.65%FpT | 4 |
| SAPIEN main | 4 | A | PASS H 2.21 / L 1.04 | PASS 0%T, reb 0 | PASS R 1.57%FpT | 4 |
| SAPIEN main | 4 | Guide | PASS H 3.84 / L 1.58 | PASS 0%T, reb 0 | FAIL R 2.73%FpT | 4 |
| SAPIEN main | 4 | LB | PASS H 0.733 / L 0.287 | PASS 0%T, reb 0 | PASS R 0.472%FpT | 4 |
| SAPIEN main | 4 | Dpad_up | PASS H 2.64 / L 1.53 | FAIL 5.64%T, reb 0 | FAIL R 2.08%FpT | 4 |
| SAPIEN cfm0 | 1 | A | PASS H 4.21 / L 1.88 | PASS 0%T, reb 0 | FAIL R 3.03%FpT | 4 |
| SAPIEN cfm0 | 1 | Guide | FAIL H 7.7 / L 2.95 | PASS 0%T, reb 0 | FAIL R 5.3%FpT | 4 |
| SAPIEN cfm0 | 1 | LB | PASS H 1.32 / L 0.556 | PASS 1.01e-06%T, reb 0 | PASS R 0.929%FpT | 4 |
| SAPIEN cfm0 | 1 | Dpad_up | PASS H 4.61 / L 2.57 | FAIL 5.71%T, reb 0 | FAIL R 3.66%FpT | 4 |
| SAPIEN cfm0 | 4 | A | PASS H 2.22 / L 1.04 | PASS 0%T, reb 0 | PASS R 1.59%FpT | 4 |
| SAPIEN cfm0 | 4 | Guide | PASS H 3.84 / L 1.58 | PASS 0%T, reb 0 | FAIL R 2.66%FpT | 4 |
| SAPIEN cfm0 | 4 | LB | PASS H 0.734 / L 0.287 | PASS 1.01e-06%T, reb 0 | PASS R 0.475%FpT | 4 |
| SAPIEN cfm0 | 4 | Dpad_up | PASS H 2.64 / L 1.53 | FAIL 5.71%T, reb 0 | FAIL R 2.08%FpT | 4 |
| MuJoCo 主组（discrete） | 1 | A | PASS H 0.00362 / L 0.00377 | FAIL 20.6%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo 主组（discrete） | 1 | Guide | PASS H 0.00204 / L 0.0021 | FAIL 21.9%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo 主组（discrete） | 1 | LB | PASS H 0.00337 / L 0.00357 | FAIL 14.6%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo 主组（discrete） | 1 | Dpad_up | PASS H 0.00917 / L 0.00958 | FAIL 18.2%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo 主组（discrete） | 4 | A | PASS H 0.00398 / L 0.00398 | FAIL 40.3%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo 主组（discrete） | 4 | Guide | PASS H 0.00228 / L 0.00228 | FAIL 46%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo 主组（discrete） | 4 | LB | PASS H 0.00359 / L 0.0036 | FAIL 29.4%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo 主组（discrete） | 4 | Dpad_up | PASS H 0.0092 / L 0.216 | FAIL 33.6%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo click_limit（诊断） | 1 | A | PASS H 0.00362 / L 0.00377 | FAIL 12.4%T, reb 0 | PASS R 1.3e-05%FpT | 4 |
| MuJoCo click_limit（诊断） | 1 | Guide | PASS H 0.00204 / L 0.0021 | FAIL 15.5%T, reb 0 | PASS R 0.000144%FpT | 4 |
| MuJoCo click_limit（诊断） | 1 | LB | PASS H 0.00337 / L 0.00357 | FAIL 7.53%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo click_limit（诊断） | 1 | Dpad_up | PASS H 0.00917 / L 0.00958 | FAIL 11.5%T, reb 0 | FAIL R 4.56%FpT | 4 |
| MuJoCo click_limit（诊断） | 4 | A | PASS H 0.00398 / L 0.00398 | FAIL 40.3%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo click_limit（诊断） | 4 | Guide | PASS H 0.00228 / L 0.00228 | FAIL 46%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo click_limit（诊断） | 4 | LB | PASS H 0.00359 / L 0.0036 | FAIL 29.4%T, reb 0 | PASS R 0%FpT | 4 |
| MuJoCo click_limit（诊断） | 4 | Dpad_up | PASS H 0.0092 / L 0.195 | FAIL 33.6%T, reb 0 | PASS R 0%FpT | 4 |
| 参考 连续曲线 | 0.00125（1.25 µs） | A | PASS H 0.00398 / L 0.00401 | PASS 0%T, reb 0 | PASS R 0.000593%FpT | 4 |
| 参考 连续曲线 | 0.00125（1.25 µs） | Guide | PASS H 0.00227 / L 0.00229 | PASS 0%T, reb 0 | PASS R 0.00085%FpT | 4 |
| 参考 连续曲线 | 0.00125（1.25 µs） | LB | PASS H 0.00359 / L 0.00361 | PASS 0%T, reb 0 | PASS R 0.00644%FpT | 4 |
| 参考 连续曲线 | 0.00125（1.25 µs） | Dpad_up | PASS H 0.00893 / L 0.00896 | PASS 0%T, reb 0 | PASS R 2.94e-06%FpT | 4 |
| 参考 降阶模型 | 0.00125（1.25 µs） | A | PASS H 0.00398 / L 0.00401 | PASS 0%T, reb 0 | PASS R 0.000593%FpT | 4 |
| 参考 降阶模型 | 0.00125（1.25 µs） | Guide | PASS H 0.00227 / L 0.00229 | PASS 0%T, reb 0 | PASS R 0.00085%FpT | 4 |
| 参考 降阶模型 | 0.00125（1.25 µs） | LB | PASS H 0.00359 / L 0.00361 | PASS 0%T, reb 0 | PASS R 0.00644%FpT | 4 |
| 参考 降阶模型 | 0.00125（1.25 µs） | Dpad_up | PASS H 0.00893 / L 0.00896 | PASS 0%T, reb 0 | PASS R 2.94e-06%FpT | 4 |

由 `experiments/common/snap_prototype/summarize.py` 从两条线各自的逐工况指标（`metrics.evaluate` 输出）汇总；未重新计算判据。我另用独立脚本从 10 条原始 trace（SAPIEN main、cfm0、implicit_load 各键与 MuJoCo）重算了 C1 的 K1、释放力和超程，与表中数值一致到显示精度。

## 3. 参考解收敛证据

| h (µs) | 对比数 | 失败数 | 最大 |Δq|/T | 最大记忆切换时间差 (µs) | 结论 |
|---|---|---|---|---|---|
| 20 | 184 | 136 | 0.0204 | 20 | 不收敛 |
| 10 | 184 | 103 | 0.00808 | 10 | 不收敛 |
| 5 | 184 | 51 | 0.00806 | 5 | 不收敛 |
| 2.5 | 184 | 29 | 0.00404 | 2.5 | 不收敛 |
| **1.25** | **184** | **0** | **0.00128** | **1.25** | **采用** |

- 184 = 2 个模型（连续参考、降阶参考）× 4 键 × 23 个单点力工况，每行与 h/2 对比。我直接读取了 `reference/convergence.json` 的全部 920 行核对上表。
- 位置差约随 h 线性下降：记忆只在接受步更新，切换时刻有一步量化，属于一阶收敛，符合预期。
- 参考解自身：K1 ≤ 0.04% Fp，释放力 0.9989–0.9997 Fr，超程 0，能量残差 ≤ 0.007% Fp·T。参考解的 C2b"按 5 个细步后进入下方"判定失败（8 个），是登记定义在 1.25 µs 步长上的字面结果（翻转需毫秒级）；完整 10 s 保持均在下方。参考解不参与 GO 判定。
- 翻转持续时间（参考值，只报告）：A 连续参考 2.47 ms／降阶参考 0.92 ms（C4），引擎在 1 ms 步长下量化为 1 步、4 ms 下为 1 步（4 ms）。连续曲线的负斜率段让翻转慢 2–3 倍，这是降阶模型丢掉的动力学。

## 4. 各后端 GO / NO-GO

**SAPIEN a3：NO-GO（登记规则）。**
- 两条分支可以表达：每步写 drive 刚度、目标，读回准确；`implicit_load` 诊断组 184/184 通过，1 ms、4 ms、两种 CFM 都一样。
- 失败来自整帧外力的施加时序：单点力（qf）组 `main` 45/184、`cfm0` 44/184 个工况全部通过。B1 静平衡映射复现直线键中行程平衡到 < 1e-6 T；4 ms 下映射轨迹越出 [0, T]，由限位接管，按键停在上止挡。
- CFM：`cfm0` 没有改变点力或探头结论；在点按保持中 `main` 停在 0.975 T、`cfm0` 到 1.0 T，与先前触底诊断一致，但不是本次的主因。
- 有条件 GO 不成立：所需的原生能力（外力逐迭代施加）在 a3 里没有暴露，本研究无法用诊断组证明它。
- 探头（真实接触约束）：A、LB 在两个步长下 K1、K5 通过，K6 只有 LB 两个步长和 A 的 4 ms 通过；A、Guide、D-pad 在 1 ms 下，以及 Guide、D-pad 斜坡在 4 ms 下，能量残差 2.1–5.3%（超 2%）；Guide 1 ms K1 = 7.7%；D-pad 超程 2.6–5.7% T。D-pad 超程随探头半径变化（4 mm 约 2.6%，7 mm 约 5.7%），直线键为 0。**推测**（未验证）原因：探头沿中位切线直线推进到"弧长 = 0.01·T"处，而键面绕轴转动，命令位置在几何上越过止挡，运动学体压过了限位。若成立，这是我登记的探头路径问题；判据不改，原样记为失败。
- 开销：Python 层每步多 3.0–3.4 µs（每步写刚度和目标）；原生实现只在切换时写，开销可忽略。

**MuJoCo 3.16.0 fork：NO-GO（登记规则），唯一失败是 K5。**
- 每步写 `jnt_stiffness` / `qpos_spring` 当步生效（同一步速度与隐式公式误差 0），16 个双分支恒载平衡误差 1.6e-16 T。
- K1–K4、K6 在两个步长、四个键全部通过（分支 RMS ≤ 0.04% Fp，翻转 1 步，释放 0.990–0.996 Fr，扰动 12/12）。
- K5：继承的原生软限位（solreflimit 0.02 s）对 0.2–1.3 g 物体几乎没有止挡作用，点力超程 159–303% T、探头 15–46% T。
- 开销：Python 层每步多 0.38–1.17 µs。
- `click_limit` 诊断（登记后追加）：用项目已批准的摇杆按压硬限位响应后，K1–K4、K6 仍全部通过（只有 D-pad 1 ms 的 7 mm 探头点按能量残差为 4.56%），但 K5 仍在 162/216 次运行中失败，最大超程从 303% T 降到 101% T（1 ms 为 32–54% T，4 ms 为 78–101% T）。原因已用数据确认：fork 的限位行只在**步首**坐标越过限位（减去 margin）时才激活。翻转那一步里按键整步自由飞过止挡，例如 A 1 ms：q 从 0.450 T 一步到 1.076 T，该步限位冲量为 0，下一步才出现 5.54e-4 N·s；Guide 4 ms 一步从 0.452 T 到 1.752 T。所以只换更硬的限位参数不够，需要预测式激活或更细的物理步。作为对照，SAPIEN 的直线键在点力和探头下超程都是 0：先前触底诊断显示，PhysX 在位置积分时把越界位置截回限位。

## 5. 登记后追加的诊断组

| 组 | 改了什么 | 为什么追加 | 结果 |
|---|---|---|---|
| SAPIEN `implicit_load`(+`_cfm0`) | 不施加外力，把载荷并入 drive 目标 q*+P/k | B1 发现整帧外力冲量使静平衡错位，需要把"翻转模型"和"载荷施加时序"分开 | 184/184 通过（两组） |
| SAPIEN `ext_iter` | 计划开启 `eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS` | 同上，验证原生修复 | a3 Python 接口未暴露，未运行；没有扩展适配器（负责人只授权了 CFM 适配器） |
| MuJoCo `click_limit` | 四个按键关节用项目已批准的摇杆按压限位响应（solreflimit 1e-6/5，solimplimit 0.9999/0.9999/0.001/0.5/2，margin 10 nm；D-pad 按 0.01 m 力臂换算为 1e-6 rad） | 主组唯一失败是软限位超程 | K1–K4 全部通过；K5 162/216 失败（最大 101% T，原因是限位按步首坐标激活）；K6 只有 1 个失败（D-pad 1 ms 7 mm 探头点按 4.56%） |

## 6. 原生实现设计建议

共同原则（本研究结果）：翻转模型 = **按状态切换原生隐式线性 drive／弹簧的两组参数**，状态只在两个位置阈值处翻转。分支内参数不变，所以原生实现只在切换事件时写参数。负斜率不进入隐式矩阵，也不做每步显式施力。载荷通路和止挡是另外两个必须单独验收的引擎能力。

### 6.1 SAPIEN a4（C++，CPU 先行）

```python
# 新增接口草案（标量 prismatic / revolute 关节）
joint.set_snap_relay(
    released=(k_H, target_H), pressed=(k_L, target_L),   # force 模式 drive 的两组参数，单位随关节类型
    press_at=q_p, release_at=q_r, damping=c, force_limit=f_max)
joint.get_snap_relay(); joint.clear_snap_relay()
joint.get_snap_state() -> int; joint.set_snap_state(z)    # 复位、回放用
articulation.get_snap_states() -> np.ndarray              # 批量读出
scene_config.external_forces_every_iteration = True       # 暴露 PxSceneFlag::eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS
link.set_cfm_scale(s); link.get_cfm_scale()               # 有范围的单连杆 CFM 接口（先前触底诊断）
```

- 插入点：`PhysxSystemCpu::step()` 在 `simulate` 之前。每个登记了继电器的 articulation 只做一次 `copyInternalStateToCache(ePOSITION)`，逐关节比较阈值；只有 z 翻转时才调用 `setDriveParams` / `setDriveTarget`，并按原状唤醒。不写 qf，因此不与调用方 qf 叠加，也不需要先前 R2 方案里"保存、恢复调用方 qf"的流程。
- 状态 z 进入 `packState/unpackState` 和 clone/reparent 的属性复制；URDF 本身不携带它，由本仓库 loader 在加载时登记（或用 sidecar）。
- 必须一起交付并重新验收的能力：外力逐迭代施加（否则单点力、qf 载荷在小质量键上仍按本研究的映射错位），再在真实接触（指尖、探头）上重跑 K1–K6。D-pad 1 ms 的残差机理要先查清。
- GPU：另写一个核函数，从 DirectGPU API 读 q，按掩码只写切换了的 DOF 的 drive；首个 simulate 之前的引导步要有明确策略。CPU 版遇到 GPU 资产应报告不支持，而不是静默忽略。

### 6.2 Isaac Lab 2.3.2 执行器

```python
@configclass
class SnapRelayActuatorCfg(ImplicitActuatorCfg):
    class_type = SnapRelayActuator
    released: tuple   # (stiffness, target) per joint
    pressed: tuple
    press_at: float; release_at: float

class SnapRelayActuator(ImplicitActuator):          # 仍是 PhysX 隐式 drive
    def reset(self, env_ids): self.z[env_ids] = 0
    def compute(self, control_action, joint_pos, joint_vel):
        flip_on = (self.z == 0) & (joint_pos >= self.q_p)
        flip_off = (self.z == 1) & (joint_pos <= self.q_r)
        self.z = torch.where(flip_on, 1, torch.where(flip_off, 0, self.z))
        control_action.joint_positions = torch.where(self.z == 1, self.target_L, self.target_H)
        self.stiffness_cmd = torch.where(self.z == 1, self.k_L, self.k_H)   # 由资产在 write 时按掩码写入
        return control_action
```

- 位置目标每个物理步都随 `write_data_to_sim()` 写入；刚度只对 z 翻转的 env/DOF 调用 `write_joint_stiffness_to_sim(..., joint_ids, env_ids)`。需要先在 Isaac 实测这一写入是否在下一次 `sim.step` 生效、开销多少。若不可行，备选是让 H、L 两分支斜率相同，只切换目标（需负责人决定能否接受平行分支）。
- 覆盖面：只在走 `write_data_to_sim()` 的标准 Lab 环境里生效；只调用 `sim.step()` 或只加载 USD 不会生效，要写清楚。`decimation` 不能当成继电器更新周期。
- 同属 PhysX 5.6.1：外力时序问题同样存在，要和 SAPIEN 同样验收；仍保持 preview 身份。

### 6.3 MuJoCo（插件／fork）

- **不建议用 passive 力插件实现分支**：插件的被动力是显式的，进不了 fork `discrete` 积分器的正刚度隐式矩阵；插件拿到的是 `const mjModel*`，按规矩不能改 `jnt_stiffness`。用插件写分支力，就回到本研究已排除的显式施力。
- 推荐（本项目自有 fork）：关节新属性 `snaprelay="kH sH kL sL q_press q_release"`。状态放在 `mjData`（例如插件状态槽，或新的 `jnt_snapstate`），在 `mj_step` 开始时按 qpos 更新。`mj_passive` 和 `discrete` 的有效刚度都读当前分支的 k 和 springref。这样分支保持隐式，`MjData` 之间不共享状态（原型里改 `mjModel` 会让同一模型的多个 data 互相干扰）。
- 过渡方案（无需改 fork）：插件只负责保存 z 和计算目标分支，由宿主在 `mjcb_control` 中写 `jnt_stiffness/qpos_spring`。这就是原型做法，限制是一个模型只能对应一个 data。
- 必须同时解决限位，而且只换参数不够：`click_limit` 诊断显示，即使用 solref 1e-6 的硬响应，翻转那一步仍会整步越过止挡（限位按步首坐标激活）。建议在 fork 中给这类关节加预测式激活：步首 q + h·v 越过 `range − margin` 时就把限位行放进本步约束，效果上接近 PhysX 对越界位置的处理。或者对这些关节使用更细的物理步（项目 MuJoCo 已有 0.5 ms 物理步、4 ms 外层的分层，需要按本协议重新验收）。不能沿用继承的软限位。

## 7. 已有研究：采纳与放弃

| 来源（调研报告） | 做法 | 决定 | 理由 |
|---|---|---|---|
| FDVV 加载/卸载双曲线（haptics §4.1） | 加载、卸载分别描述 | 采纳 | 降阶 H/L 两分支和参考解的两条曲线都基于它 |
| Preisach／继电器双阈值记忆（numerics §4.3） | 按位置阈值切换，有记忆 | 采纳 | 不按速度符号切换；扰动工况 K4 全部通过（在载荷正确进入时） |
| 正切线隐式、残余显式（numerics §2.3；fork discrete 的 PSD 截断） | 正刚度隐式，负刚度保留在显式残余里 | 部分采纳 | 只保留"正刚度隐式"：每条分支都是正斜率、整条隐式。负斜率用跳变代替，不要显式残余，因为 R2 toy 和本次 SAPIEN 外力结果都表明小质量下显式施力在 1/4 ms 不可靠 |
| 带符号负刚度进隐式分母 | 隐式处理负刚度 | 放弃 | R2 证明它把不稳定平衡错误地数值稳定住 |
| 每步显式非线性力（qf）／显式 Isaac 执行器 | 按 q 采样整条曲线 | 放弃 | 1/4 ms 下振荡；本次又证明 PhysX 整帧外力本身对小质量就失真 |
| MuJoCo 原生三次多项式刚度（backends §2） | 单值非单调弹簧 | 放弃作主方案 | 无记忆，负切线在 discrete 中被截断，不能给出加载、卸载两种力 |
| SmartKnob／CHAI3D 正刚度支路 + 阈值换中心（haptics §6.3–6.4） | 降阶 click | 采纳为降阶模型，并标注代价 | 与本模型同构；代价按其提示实测：翻转时间比连续参考短 2–3 倍，释放能量在切换时耗散 |
| Tilia/VRTK 原生 drive 目标切换（engines §6.1） | 用原生关节 drive 切换目标 | 采纳 | 本模型的实现方式就是切换原生 drive／弹簧参数 |
| Drake DoorHinge 势能核算（engines §4.1） | 力和势能一起给出 | 采纳 | 作为 K6 做功–能量收支 |
| 细步长参考 + 收敛（engines EW；numerics §8） | 用收敛的参考解对照 | 采纳 | 第 3 节 |
| 限位单独诊断（numerics §5；R3 触底诊断） | 止挡与力律分开看 | 采纳 | K5 单列，CFM 诊断组，MuJoCo 软限位被单独定位为唯一失败 |
| `eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS`（numerics §9.2） | 外力逐迭代施加 | 想采纳但不可用 | a3 Python 接口未暴露；列为 a4 必需能力 |
| armature／质量缩放（numerics §6；RoboPianist；Bullet Spring2） | 加惯量求稳定 | 放弃 | 改变模型本身；负责人要求不用它掩盖问题 |
| Bouc–Wen（numerics §4.4） | 平滑滞回 | 放弃 | 不能表达翻转屈曲 |
| Filippov／Moreau 集值隐式（numerics §4.2、§5.1） | 集值隐式离散 | 放弃（本阶段） | 需要改求解器，超出原型范围 |
| PMI 被动中点积分（haptics §3.5） | 另一套积分框架 | 放弃 | 不能套在现有引擎外力回调上 |
| ESA Earwig 机构几何双稳态（engines §4.2） | 正刚度 tendon + 几何 | 放弃 | 没有 1708 硅胶碗几何／材料数据 |
| 游戏引擎 Tween／位置插值（engines §6.2–6.4） | 动画按钮 | 放弃 | 没有反力，不适合机器人接触 |

## 8. 我自行决定的选择

- 占位位置比例 0.45／0.65／0.30／0.15、预压 0.30 Fp、释放力 0.35 Fp（协议登记时决定）；谷值扰动工况落在滞回带内，因此预期切换为 0；另加只报告的"释放力附近扰动"C3r。
- 阻尼用已构建值，作为主组的一部分（不是额外阻尼）；重力关闭；D-pad 只取向上半程并在中位设止挡。
- 参考解止挡取完全非弹性（真实恢复系数未知，为 null）；RK4 + 42 次二分定位事件。
- MuJoCo 分支表达选关节被动弹簧（fork `discrete` 会把正刚度放进隐式矩阵），不选位置执行器（其位置导数不进入隐式矩阵）。
- 登记后追加的诊断组（第 5 节）和对 B1 门槛的重新归类：B1 门槛把"能否表达两条分支"和"整帧点力能否到达静平衡"混在一起，是我的门槛设计问题；机理经我独立复现后，分成"可表达（通过）"和"整帧点力静平衡（失败，记为发现）"。
- SAPIEN：drive 力上限 1e6、关节速度上限 1e6（避免另一个限幅混入）；探头接触偏移 10 µm、摩擦 0；绑定 24 号核。MuJoCo：探头和键帽接触参数沿用项目试用响应；D-pad 的 margin 按 0.01 m 力臂把 10 nm 换算为 1e-6 rad。
- 汇总表格式与"no snap"计数方式由我定义（只做汇总，不改判据）。

## 9. 复现与数据

- 脚本：`experiments/common/snap_prototype/`（协议、指标、参考解、汇总）、`experiments/mujoco/snap_prototype/`、`experiments/robotwin/snap_prototype/`（含 CFM 诊断适配器源码与来源记录）。
- 原始数据（不入库）：`build/experiments/snap_prototype/{reference,mujoco,sapien}/`，以及 `trackA_REPORT.md`、`trackB_REPORT.md`（逐工况数值、全部失败清单、图、开销原始样本、命令）。
- SAPIEN 在 `$NODE_ROOT/xgp-snap-20261119-snap` 上用 `$NODE_ENV`（3.0.3+concon.physx5.6.1.a3）CPU 运行，固定单核；MuJoCo 在本机现有环境运行，未安装、未升级任何包。未改 `src/`、`references/`、默认值和引擎源码。

---

# Phase 2：根因逐层解决（2026-11-20）

负责人指示（经主会话转达）：正面解决第一阶段 NO-GO 背后的引擎根因，原生优先、便于上游接受；按 L1→L4 逐层，只有证据表明当前层解决不了才往下走。L1 = 用引擎已有功能在资产或加载器里配置；L2 = 暴露引擎已有能力的薄绑定；L3 = 官方扩展点；L4 = 改引擎核心（只能选择性开启，且须先写设计和上游 issue 草稿、经负责人批准）。

## Phase 2 结论先行

1. **SAPIEN：GO（在本研究的单自由度原型与整手柄冻结套件范围内）。** 采用的组合是：
   - L2 薄绑定：场景创建时开启 PhysX 已有的 `eENABLE_EXTERNAL_FORCES_EVERY_ITERATION_TGS`。另建 wheel `3.0.3+concon.physx5.6.1.a3.l2dev1`，只在 a3 上加两项绑定，PhysX 补丁不变；
   - L1 配置：把按键所在 articulation 的位置迭代提高到 1 ms 32/1、4 ms 128/16；
   - 按键 CFM 保持默认 0.025。CFM=0 这项绑定已经做好，但不需要用。

   在 v2 全矩阵上：单点力 184/184、探头 32/32 通过，两个步长、四个键全部满足 K1–K6。整手柄冻结 timestep 套件对比基线没有回归：1 ms 59/60 → 59/60；4 ms 57/60 → 59/60，L3、R3 由失败转为通过；唯一失败是历史已知的 Pair。代价是整手柄实时倍数下降：1 ms 2.64× → 2.06×，4 ms 5.49× → 3.81×（共享节点测量）。
2. **MuJoCo：在 L3 下 GO，但成本高，建议走 L4（需要负责人批准）。** 采用：
   - L1：每个 mjData 一个 affine 执行器表达双分支，z 写入 `ctrl`，不再每步改 mjModel；
   - 项目已批准的摇杆按压硬限位响应；
   - L3：`mjcb_control` 中的接触感知"止挡预测器"。它在私有 scratch mjData 上做完整前向，找出把预测终点放在止挡上的力。

   v2 全矩阵 216/216 通过（最大超程 2.3e-8% T，K6 最大 0.00016% Fp·T）。不加预测器时 216/216 都因 K5 失败（最大超程 303% T）。代价：夹具平均 151–160 µs/步；估算在已构建的整手柄模型上每步额外约 330–380 µs 前向计算（p90 约 1.0 ms）。L1 有界搜索最好只能到 16.35% T，见 RC3 阶梯表。L4 设计与 issue 草稿已写好，未实施、未提交。
3. **Isaac（只做调研）：** 同属 PhysX 5.6.1，三项根因同样存在。Isaac Lab 2.3.2 已有 `PhysxCfg.enable_external_forces_every_iteration`（默认 False），3.0 起默认 True。cfmScale 只能直接写 USD 属性 `physxRigidBody:cfmScale`。位置迭代通过 articulation 属性设置。本阶段未运行。
4. **需要负责人决定的事项**（见末节）：MuJoCo 是否批准 L4；SAPIEN 的 l2dev1 wheel 与迭代提升是否进入生产；三份上游草稿（SAPIEN 两个、MuJoCo 一个）是否提交。

## 协议 v2（2026-11-20 登记，提交 `48b2779`，在任何重跑之前）

只改两处定义，其余判据不变：
- C2b 的"处于按下状态"改在保持段 [hold_start, hold_start+2 s) 内判定，避开毫秒级翻转本身。第一阶段在 1.25 µs 参考解上按"越峰后 5 个细步"判定，属于定义失误。
- D-pad 探头沿 dpad_vertical 轴的圆弧运动：杠杆半径 + 球半径，沿键面法向。第一阶段走中位切线直线，命令终点不在 q=T 处。

GO 的要求：四个键、1 与 4 ms、单点力与探头，所有判据全部通过。共享模块实现并自检：v1 重算与历史数值逐位一致；8 条参考 C2b 在 v2 下通过；人工构造的"保持期在上方"轨迹在 v2 下失败。

## 根因与阶梯表

### RC1：PhysX TGS 整帧外力 → 帧首冲量（SAPIEN；Isaac 同源）

| 层 | 候选 | 证据 | 结果 |
|---|---|---|---|
| — | 项目基线（10/1，64/16） | 静平衡误差最高 76.7% T；一维映射复现中行程平衡到 <1e-6 T | 失败 |
| L1 | 提高迭代（64/16、255/64）、acceleration 驱动、点力／wrench 等其他公开施力接口 | 各 0/8 至 1/8 个分支平衡通过 | 失败 |
| L1 | TGS 1/1、PGS | 平衡全通过、单点力 184/184；但探头接触 0/32、6/32（K1/K6） | 失败：以牺牲接触为代价，判为不能无妥协地解决 |
| L2（诊断适配器） | 运行时 `setFlag` | 头文件中不在 `eMUTABLE_FLAGS` 内；release 构建读回位改变，但求解器上下文在建场景时已固定；48 条与基线逐位相同 | 无效（只能在创建时设置） |
| **L2（薄绑定）** | `PhysxSceneConfig.enable_external_forces_every_iteration` | 外力在每个 TGS 位置迭代按 dt/N 施加；A 1 ms 的平衡误差 12.813% → 0.000006% T；v2 单点力 184/184 | **采用** |

### RC2：PhysX 限位触底帧内回弹（SAPIEN）

| 层 | 候选 | 证据 | 结果 |
|---|---|---|---|
| — | 机理 | 5.6.1 中 prismatic 越界被硬截到限位且不施加冲量（NVIDIA 已在 5.7.0 删除此缺陷）；SAPIEN `toleranceLength=0.1` 使有效 CFM 为 PhysX/Isaac 默认的 10 倍（R·S=0.8 vs 0.976） | — |
| L1 | `tolerance_length=1` | 仍不过：Guide 4 ms 0.977 T | 失败 |
| L2 | 按键 link `cfm_scale` = 0（适配器 → 绑定） | 触底保持 16/16 | 可行，但不需要 |
| **L2** | 外力逐迭代 flag | 按力调度后触底保持通过；flag+boost 组合不需要 CFM=0（三修组合也通过，属多余改动） | **由 RC1 的 L2 一并解决** |

### RC3：MuJoCo fork 限位按步首坐标激活 → 一步穿越

| 层 | 候选 | 证据 | 结果 |
|---|---|---|---|
| — | 机理 | 32 个点力穿越步全部"步首在限位内、步末越过、该步 0 行 0 冲量"；不含翻转模型的撞击夹具同样 0.9→1.1；我本人独立复现 | — |
| L1 | 硬 solref（正、负两种形式）、solimp、margin（±range 补偿）、0.5/0.25/0.125 ms 子步、其他积分器 | margin 同时平移激活点与零点；最好 16.35% T（0.125 ms）；Euler/RK4/implicit/implicitfast 在硬响应下不稳定 | 失败（有界搜索） |
| L3 | `mjcb_passive` 自由步预测 | K5 通过，探头 K6 失败 2.9–22.5% Fp·T（不考虑接触） | 失败 |
| **L3** | `mjcb_control` 接触感知预测器（scratch mjData 完整前向 + 力二分） | v2 全矩阵 216/216；平均 24 次 scratch 前向/步 | **采用（暂时）**，成本高，且只在单标量夹具上验证过 |
| L4（设计） | 选择性开启的"标量限位预测行"：discrete + Newton/CG 下始终实例化两侧限位行，保持真实距离与 margin | 利用 discrete 在步末求参考的特性，可覆盖由加速度驱动的翻转；只看步首速度的预测不行（A C1 1 ms：q+h·v 只有 0.4508 T，步末却到 1.0755 T） | 待批准 |

另外，双分支表达在 MuJoCo 中改为 L1 的 affine 执行器：`gaintype=affine`、`biastype=affine`，u=z，偏置为 −k_z(q−q_z*)，隐式刚度经 `mj_effActuation` 进入度量。与第一阶段改模型的写法相比，C1/C4 轨迹最大差 4.96e-6 T，切换事件完全相同。

### RC4（Phase 2 新发现）：SAPIEN 探头接触通路欠收敛

| 层 | 候选 | 证据 | 结果 |
|---|---|---|---|
| — | 现象 | 基线探头 12/32：K6 2.1–5.3% Fp·T，Guide 1 ms K1 7.7%，D-pad 4 ms 上止挡超程 1.48% T（撤探头时，不是触底） | — |
| — | 计量假说 | 被动线性对照用真实探头运动审计，仍有能量缺口 → 不只是帧平均做功的计量问题 | 部分否定 |
| L1 | contact/rest offset（1–100 µm）、关闭 PCM、enhanced determinism | 全部仍是 12/32 | 失败 |
| **L1** | 只提高按键 articulation 的位置迭代：1 ms 32/1，4 ms 128/16 | 探头 32/32；最差 K1 1.45% Fp，K6 1.07% Fp·T，K5 0.14% T | **采用** |

### 最终组合与我的核验

- SAPIEN `l2_flag_boost`：flag + 迭代提升 + 默认 CFM。1,080 条轨迹独立重评分、零错误。我用自己的脚本从原始轨迹抽查重算 K1、超程和 K6（用自己写的分支势能做功收支）：探头最差 K1 1.45% Fp、K6 ≤1.01% Fp·T、超程 ≤0.09% T；C1 的 K1 ≤0.09% Fp。与报告一致。
- MuJoCo affine + L3：我抽查 12 条原始轨迹，全部在 [0, T] 内（六位有效数字），每条正好按下、松开各一次。
- 整手柄套件（SAPIEN，只读冻结判据，按 S7 的不可变快照绑定资源）：116 个原本通过的用例全部保持；4 ms 的 L3、R3 改善；套件顶层 `accepted=False` 保留原样，因为它会检查迭代数必须等于政策值。为让套件加载 l2dev1，实验包装器在内存中加入了这一确切版本号（native-cone 白名单），`src/` 未改，例外有记录。

## 各后端 GO / NO-GO（Phase 2）

| 后端 | 结论 | 采用层 | 理由 |
|---|---|---|---|
| SAPIEN | **GO（研究范围内）** | L2 flag 绑定 + L1 迭代提升 | v2 全部判据通过；整手柄冻结套件无回归；代价是实时倍数下降约 22–31% |
| MuJoCo | **GO（L3，带成本保留）** | L1 affine 继电器 + L3 预测回调 | v2 全部判据通过；每步数百 µs，且只在单标量夹具上验证；建议 L4 |
| Isaac | 未运行 | — | 研究项：flag、cfmScale、迭代都有原生入口 |

未解决的问题（如实列出）：
- D-pad 在 a3 基线 1 ms 下与一维映射的残差（0.055 T、0.18 T）仍未解释。开启 flag 后这一点不再影响结论。
- D-pad 单点力回放的冲量收支不闭合，已从能量因果结论中排除。
- MuJoCo L3 在多按键耦合情形未验证。

## 上游草稿（未提交）

- SAPIEN（`experiments/robotwin/snap_prototype/l2_binding/UPSTREAM_DRAFTS.md`）拆成两个 PR：
  - (1) 场景配置项 `enable_external_forces_every_iteration`：需要 PhysX ≥5.4，上游 SAPIEN 仍在 5.3.1，应挂到维护者的 5.11 迁移分支；须注明 PhysX #607 幻影关节力、5.6.1 中 `linkIncomingJointForce` 少报；
  - (2) link `cfm_scale`：保留 setParent／clone 两条重建路径，可直接基于 `dev`。
- MuJoCo（`build/experiments/snap_phase2/mujoco/ISSUE_DRAFT.md`、`L4_DESIGN.md`）：按 Feature-Request 模板写成"可选开启的标量限位预测行"，附不含资产的最小复现 `minimal_impact.py`。维护者倾向把功能做成插件，但限位行无法通过插件插入（插件没有导数接口，也不能增加约束行），草稿中说明了这一点。

## 需要负责人决定

1. **MuJoCo L4**：是否批准在我们的 fork 中实现选择性开启的标量限位预测行（先发 issue、带测试和文档、不改默认值），以取代 L3 预测器的高成本？
2. **SAPIEN 进入生产**：是否采用 l2dev1 wheel（或待上游合并后换版本），以及把手柄 articulation 的迭代政策从 10/1、64/16 改为 32/1、128/16（实时倍数代价见上）？这些都会改变默认值，本研究没有改动。
3. **上游提交**：三份草稿是否以及何时提交。

## Phase 2 过程记录

- 研究（5 个子代理）报告在 `build/experiments/snap_phase2_research/{a..e}/REPORT.md`。子代理环境不允许写文件，由我原样落盘。
- 我的失误：合并 MuJoCo 任务分支后，在复制其忽略目录 `build/` 之前执行了 `git worktree remove`，删除了 MuJoCo Phase 2 全部输出。已由同一 Codex 会话按已提交脚本重新生成；所有判定相关数值逐位一致，只有共享机器上的计时有变化（见 `REGENERATION_COMPARISON.md`）。
- 原始数据：`build/experiments/snap_phase2/{sapien,sapien_l2,mujoco}/`。各报告：S_REPORT、S2_REPORT、S3_REPORT、S4_REPORT、B2_REPORT、M_REPORT。
