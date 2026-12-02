# Isaac 单关节按压阈值力可行性检查

日期：2026-11-06。只写本实验目录；没有修改 `src/`、RoboTwin 文件或共享环境，没有提交。

## 结论

**推荐目标位置 0、原生 force drive（k=1000 N/m、c=2.8 N·s/m）加 −7.4 N 的原生关节 effort。** 本机 GPU TGS 的四个预登记设置中，原生 tensor effort 只设置一次、每步设置，以及 Lab effort buffer 设置一次但每步 flush，三者的 q 轨迹逐样本完全相同，12/12 组满足三项统一判据。推荐本次实测的 dt=0.001 s、位置迭代 4、速度迭代 1；这一设置在 7.8 N 采样处的原始行程比例为 0.96149。

目标 −7.4 mm 的 drive 在 dt=0.004 s、位置迭代 4 时完全锁死；其余三组虽能运动，也均不满足统一判据。不能把“数值上能动”当作阈值开关验证通过。

**这台机器实际加载的 PhysX SDK API 版本是 5.6.1。** 扩展版本为 `107.3.26`，两者不是同一个版本号。正式结果保存 `/proc/self/maps` 读取的已加载库清单；对应 `libPhysXGpu_64.so` 的 `PxCreateFoundation` 反汇编比较版本值 `0x05060100`。按官方固定 tag 的版本头解码为 5.6.1。哈希与反汇编分别见 `environment_and_after.txt`、`physx_sdk_binary_evidence.txt`。这确认 SDK API 版本，不表示本机所有补丁与公开源码逐字节相同。

## 统一预登记与边界

共同判据、力程和评分实现位于 `../../mujoco/threshold_check/protocol.json` 与 `metrics.py`，正式运行前已登记，不依据结果修改。所有正式 result 中有同一 protocol SHA256。模型只有一个 Z 轴 prismatic DOF、固定根、无重力、无碰撞，质量 0.004 kg、range [0,0.0004] m。先零力静置 1 s，再 3 s 从 0 线性增加至 12 N、3 s 降至 0、最后 1 s 恢复。每物理步记录该步外力与步末 q；信号为原始 q/0.0004，不裁剪、不二值化。

起动力判据为连续五次 q>1e−7 m 的第一采样对应外力在 [7.03,7.77] N。窗口取加载阶段原始信号首次向上经过 .05 和 .95 的线性插值力差，须≤1 N；缺少任一交点即失败。复位判据为恢复末信号≤.05，同时另报卸载结束信号和整个 q 范围。

外力沿移动 cap 的 Z 轴，通过原生 tensor link-force 接口施加；固定根承担反力。两种 drive 实现的外部加载接口、质量、阻尼、行程、力限完全相同。恢复力为连续线性力律，没有机械突跳、开关位或接触弹片模型。

参数来源与适用范围：

- 7.4 N、1000 N/m、0.4 mm 是用户指定的设计力律和行程。
- 4 g、阻尼比 0.7 来自当前 `backends/common/physical.py` 的 stick-click 分支及 `references/full_controls.json`；c=2×.7×sqrt(1000×.004)=2.8 N·s/m。它们是现有模型假设，不是硬件实测值，硬件不确定区间未知。
- drive 最大力 10.4 N 继承当前公共配置；行程内恢复力为 7.4–7.8 N，未达到此限。此最小检查不叠加公共后端另有的 0.14 N·s/m 被动阻尼，隔离指定 drive 阻尼本身。
- 每个 body 采用显式对角转动惯量 1e−7 kg·m²；本模型只允许平移，转动惯量不决定 slide 轴等效质量。这是合成夹具数值，不是控制器惯量证据。
- 合成模型 velocity limit 显式设为 10 m/s，以免速度限成为阈值实验的额外条件；记录到的最大原生速度小于 0.936 m/s，未触及该限。当前公共层的 0.2 m/s 速度策略未在本次最小模型中验证。推荐 effort 路线的最大速度为 0.0857 m/s 以下。

## 正式 TGS 敏感性矩阵

位置迭代在**不同应用窗口**执行，PhysicsScene 的 min/max 均固定为该值，articulation 的 USD 迭代也一致。速度迭代 min=max=1，`enable_external_forces_every_iteration=False`。这避免 GPU scene 同时存在不同 articulation 迭代时由最大值影响对照。四次正式应用只运行单次 8 s 仿真，计算窗口各约数秒至十余秒。

| dt (s) | 位置迭代 | 实现 | 起动力 N | .05→.95 窗口 N | 峰值信号 | 恢复末信号 | 三项判据 |
|---:|---:|---|---:|---:|---:|---:|---|
| 0.001 | 16 | offset | 6.492 | 3.3607 | 0.994796 | 0 | 失败 |
| 0.001 | 16 | effort_once | 7.404 | 0.366789 | 0.999798 | 0 | 通过 |
| 0.001 | 16 | effort_every | 7.404 | 0.366789 | 0.999798 | 0 | 通过 |
| 0.001 | 16 | lab_buffer_once | 7.404 | 0.366789 | 0.999798 | 0 | 通过 |
| 0.001 | 16 | usd_force | 0.004 | 0.366789 | 0.999829 | -0 | 失败 |
| 0.001 | 4 | offset | 6.3 | 2.67003 | 0.988262 | 0 | 失败 |
| 0.001 | 4 | effort_once | 7.404 | 0.365936 | 0.999896 | 0 | 通过 |
| 0.001 | 4 | effort_every | 7.404 | 0.365936 | 0.999896 | 0 | 通过 |
| 0.001 | 4 | lab_buffer_once | 7.404 | 0.365936 | 0.999896 | 0 | 通过 |
| 0.001 | 4 | usd_force | 0.004 | 0.365936 | 1 | 0 | 失败 |
| 0.004 | 16 | offset | 7.376 | — | 0.927345 | 0 | 失败 |
| 0.004 | 16 | effort_once | 7.408 | 0.41149 | 0.997173 | 0 | 通过 |
| 0.004 | 16 | effort_every | 7.408 | 0.41149 | 0.997173 | 0 | 通过 |
| 0.004 | 16 | lab_buffer_once | 7.408 | 0.41149 | 0.997173 | 0 | 通过 |
| 0.004 | 16 | usd_force | 0.016 | 0.412267 | 0.997622 | -0 | 失败 |
| 0.004 | 4 | offset | — | — | 0 | 0 | 失败 |
| 0.004 | 4 | effort_once | 7.408 | 0.406946 | 0.999304 | 0 | 通过 |
| 0.004 | 4 | effort_every | 7.408 | 0.406946 | 0.999304 | 0 | 通过 |
| 0.004 | 4 | lab_buffer_once | 7.408 | 0.406946 | 0.999304 | 0 | 通过 |
| 0.004 | 4 | usd_force | 0.016 | 0.407643 | 1 | -0 | 失败 |

正式 20 组中：offset 0/4，三种 effort 路线合计 12/12，USD force 与 tensor 外力混用的配置 0/4。所有正式 q 均在 [0,0.0004] m 内（IEEE 负零按零处理），没有靠负穿透通过复位判据。

`summary.json` 对四个设置分别比较三个 effort 路线的全时间序列；最大 q 差均为 **0 m**。dt=.004 s 下 .95 交点位于约 7.835–7.840 N，且离 7.8 N 最近的离散加载点实际为 7.792 N，信号为 .746–.788。dt=.001 s 下 .95 交点为 7.7953–7.7955 N，7.8 N 点为 .96095–.96149。因此若目标特别强调约 7.8 N 就接近全行程，应采用这次已实测的 1 ms 设置；不能只凭三项判据把 4 ms 的动态滞后省略。

最初两次预跑把 4/16 两种 articulation 迭代放在同一 GPU scene（scene min=4,max=16），对应 `output/dt_0.004/`、`output/dt_0.001/`；两行轨迹相同，后续通过分应用 min=max 的单因素设置解决。它们完整保留，但不计入正式敏感性矩阵。`attempt1` 只是 tar 路径错误导致远端缺少启动脚本，没有启动仿真；`attempt2/3` 是上述预跑日志。正式执行使用 `final_dt_*_pos*.log` 和 `output/dt_*_pos*/`。Kit 日志同 dt 文件会被后续同 dt 覆盖，保存的 `kit_0.004.log`、`kit_0.001.log` 对应各自最后一次 pos16 窗口。

## 持久性：调用方需要每步施加吗

| 接口 | 本次实际调用 | 实测/源码结论 | 调用方要求 |
|---|---|---|---|
| `UsdPhysics.DriveAPI`，目标 0 | USD author 一次，初始同步 target 一次 | drive 自己持续计算 kq+cqdot | 不需调用方每步计算恢复力 |
| 原生 `root_physx_view.set_dof_actuation_forces` | 只在初始时写 −7.4 N 一次，循环只加载外力并推进 physics | 完整 8 s 中持续有效，和每步写完全相同 | 本次原生运行方式无需每步重写；后续其他 effort 写入会覆盖缓存 |
| 相同 tensor effort 每步写 | 每物理步写 −7.4 N | 与 once 完全相同 | 可按调用方已有控制生命周期写入 |
| Lab `set_joint_effort_target` | 只 setter 一次，但每步 `write_data_to_sim()` | setter 只写 Lab buffer；flush 每步 `_apply_actuator_model()` 后写原生 `set_dof_actuation_forces` | 无需每步重新 setter；若遵循 Lab 标准流程，调用方仍每步 flush，它会重新提交 effort |
| USD `PhysxForceAPI` | 在 cap 上 author 一次，局部轴 −7.4 N，force 模式、enabled | 与 tensor 外力混用的四个完整 ramp 没有预压阈值；下述隔离对照也不持续加速 | 不能作为当前 Lab 手动 stepping 路线已经验证的永久 USD 预载方案 |

Lab 路线不能与 raw once 盲目混用：若 Lab buffer 保持默认零，但随后每步 flush，它会写零 effort，覆盖原生 once 的值。正式 once 组在初始化写入后没有再调用自己的 `write_data_to_sim()`；Lab buffer 组显式把 buffer 设成 −7.4 N。这一区别在 `probe.py` 和归档 `lab_effort_source.txt` 中可直接核对。未测试 reset/重新初始化后的值继承，调用方在这些边界应按自身初始化流程恢复预载。

### USD force 的最小区分对照（已执行）

候选原因：完整 ramp 中 USD force 没有预压，可能是 tensor body-force 覆盖，也可能与当前手动 stepping 的 USD force 生命周期有关。`usd_control.py` 让两组 cap 只有 enabled/disabled 属性不同：关闭驱动（k=d=0）、限位扩大到 ±1 m、无重力、**没有任何 tensor force 或 Lab flush 调用**。质量仍为 4 g。先 10 步 `render=False`，再 10 步 `render=True`，dt=1 ms。

结果：disabled 始终 q=v=0；enabled 初始化后已有负速度，正式观测的 20 步速度始终为 −1.85000038 m/s，q 线性变化。若 −7.4 N 每步持续有效，a=−7.4/.004=−1850 m/s²，速度每步应再下降约 1.85 m/s；实际没有此增量。打开 render 也没有恢复持续加速。

这说明 USD 力方向和单位能够生效，但**在本次初始化和 Lab 手动物理步的生命周期下，author 一次没有形成持续预压力**。因此不能把完整 ramp 的失败仅归因于每步 tensor 力覆盖，也不能说 PhysxForceAPI 在所有 Isaac 用法都不支持 articulation。标准 Kit app loop、其他 simulation 接口的行为不在本次已验证范围。详细原始值见 `output/usd_control/result.json`。

## 版本、原始证据与复跑

运行栈：Python 3.11.15、Isaac Sim metadata 5.1.0.0，Sim VERSION `5.1.0-rc.19+release.26219.9c81211b.gl`；Lab VERSION 2.3.2（metadata 0.54.2）；torch 2.7.0+cu128。本次通过现有 B0 解释器启动，进程级前置其 `lib` 目录处理 libstdc++，AppLauncher 完成后才导入/author USD。没有安装依赖。

- `probe.py` / `run_remote.sh`：最小模型、正式矩阵和 B0 启动方式；解释器与临时根由环境变量注入。
- `summary.json`、`output/dt_*_pos*/result.json`、各组 CSV：统一指标、native drive/limit 读回、完整每步数据、loaded-library maps。
- `output/dt_*_pos*/single_joint.usda`：实际合成原生资产；未读入控制器或手部资产。
- `physx_sdk_binary_evidence.txt`：已安装 GPU 库的 `PxCreateFoundation` 反汇编与 SHA256；`environment_and_after.txt` 保存栈版本、库哈希和结束时 GPU 状态。
- `output/dt_*_pos*/lab_effort_source.txt`：本机实际导入的 Lab setter、flush 和 actuator-model 源码；result 同时保存实际 articulation 源文件 SHA256。
- `usd_control.py`、`output/usd_control/`：无其他施力调用的 USD force 生命周期对照。

复跑时把本目录的脚本、共同 protocol/metrics 放在一个隔离远端工作目录；设置 `XGP_THRESHOLD_PYTHON` 为 B0 现有解释器、`XGP_THRESHOLD_ROOT` 为该目录。分别执行 `bash run_remote.sh 0.004 4`、`0.004 16`、`0.001 4`、`0.001 16`；最小 USD 对照用 `bash run_remote.sh control`。只运行 headless，不需要控制器资源。每次 launcher 自带 180 s 超时，应用使用 B0 已验证的 `skip_cleanup=True` 退出。

一手来源（读取日期 2026-11-06）：

1. [PhysX 5.6.1 固定 tag 版本宏](https://raw.githubusercontent.com/NVIDIA-Omniverse/PhysX/107.3-physx-5.6.1/physx/include/foundation/PxPhysicsVersion.h)：API 版本编码，与本机二进制核对。
2. [Omni Physics 107.3 PhysX Schema](https://docs.omniverse.nvidia.com/kit/docs/omni_physics/107.3/dev_guide/schemas/physxschema.html)：drive、PhysxForceAPI 的单位/模式/坐标系；本次另读安装版 generatedSchema.usda，确认 force 模式必须显式设置，避免默认 acceleration 模式。
3. [PhysX articulation drive 文档](https://nvidia-omniverse.github.io/PhysX/physx/5.6.0/docs/Articulations.html)：隐式 drive 的原生性质；实际运行版本以本机二进制证据为准。
4. [Isaac Lab articulation 交互教程](https://isaac-sim.github.io/IsaacLab/v2.0.0/source/tutorials/01_assets/run_articulation.html)：effort target 与 write_data_to_sim 的调用关系。教程版本较早，关键生命周期结论以本机已归档源代码和 once/every 对照为准。

本次只验证合成单关节的动力学可行性，不等于控制器几何、接触、硬件按键参数或 RL 验证。

清理已完成：`cleanup.json` 确认本任务临时根已删除、清理前没有该目录的 probe 进程；没有终止他人进程。结束时 GPU 读回约 376 MiB、4%，compute-app 查询为空。
