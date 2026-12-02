# SAPIEN / PhysX 5.6.1 第一阶段独立验收

2026-11-07。结论：**按原任务书的第一阶段范围验收通过**。本次重新运行了最终 wheel 的 CPU、GPU 短测和真实 RoboTwin reset，并独立计算数值判据。该结论限于引擎移植可行性；生产手柄的新摩擦参数接入和完整接触验收仍未完成。

原任务书：`build/handoff/20261107/codex_sapien_port_a1.md`。原交付报告及证据：`build/experiments/stick_click_threshold/sapien_port_a1/`。原任务要求在最小模型和回归冒烟完成后停下。

## 验收对象与方法

版本为 `3.0.3+concon.physx5.6.1.a1`，Python 3.10，PhysX `107.3-physx-5.6.1.concon-patch0`。验收 wheel：

```text
sapien-3.0.3+concon.physx5.6.1.a1-cp310-cp310-manylinux_2_35_x86_64.whl
SHA256: 36497d0ed37453dc18ce28d6d75413cad321b6c8fd5602003baa6365d21cf24c
```

源码仍以任务指定的 SAPIEN 提交 `731622eac5b140b320076c8a1b6eb4b553c3ccd4` 为基线，分支为 `concon/3.0.3-physx5.6.1-friction`。独立复核了新摩擦绑定、clone/reparent 保存逻辑、GPU runtime 打包逻辑和构建脚本。20 个交付源码文件与原源码清单相符；wheel 中 1150 个带摘要的 RECORD 条目全部相符，包含项目及 PhysX 许可证。本机和节点各 1145 个安装载荷文件与最终 wheel 逐字节一致；安装器迁移并改写 shebang 的命令脚本不计入该逐字节比较。

本次直接使用原有隔离环境中的最终 wheel，不重装共享环境、不重新编译引擎。构建成功和工具链版本由已保存的源码、脚本、依赖清单和构建日志支持；本次没有宣称从空环境重建成功。

## 实际重跑结果

| 边界 | 本次执行 | 结果 |
|---|---|---|
| CPU 摩擦起动 | 新旧接口 × 3 档预压 × 正反向 × 3 次，共 36 条件 | 全部达到原判据 |
| 动摩擦与粘性项 | 3 种组合 × 4 种速度 × 2 种步长，共 24 条件 | 最大相对误差 0.200963%，低于 5% |
| 生命周期 | 初始、移除/加入 scene、clone、子树 reparent；重挂载后两档制动力矩 | 参数及制动行为通过 |
| 求解器补充对照 | PGS/TGS × 3 档预压 × 0.0018/0.0022 N·m，共 12 点 | 低档静止、高档运动，全部通过 |
| 手柄集成 | SDF、20 个活动关节、20 步 CPU 物理、非零信号往返 | 通过 |
| GPU dynamics | 最终 wheel，20 步，状态写读、DLPack、原生广义力驱动 | 通过，3.051 秒 |
| RoboTwin reset | 最终 wheel，真实 `stack_blocks_two`，seed 0，2500 步稳定检查及四路 RGB | 通过，含追加步进和观察共 39.557 秒 |

GPU dynamics 与 reset 串行执行，分别设置 30 秒和 180 秒时限；沿用原任务明确授权的 GPU3，显式指定物理/渲染设备，没有启动 GUI。执行前检查了显存、利用率及计算进程，执行后未留下本次计算进程。

主扫描沿用预登记修订后的 **PGS**，没有改生产默认 TGS。每档力矩重置到相同静止状态，避免累计姿态漂移影响首动判断。独立评分脚本在 `tests/acceptance/robotwin/sapien_port_review.py`，检查条件矩阵、实际阈值、位移/速度、量纲和生命周期数值，不只读取原报告的通过标记。

### 预压耦合对照

| click 预压 / N | 旧摩擦系数 0.1：起动档位 / N·m | 新摩擦设定 0.002 N·m：起动档位 / N·m |
|---:|---:|---:|
| 0 | 0.0005 | 0.00201 |
| 2 | 0.0745 | 0.00201 |
| 7.4 | 0.2745 | 0.00201 |

新接口的 18 个起动条件全部为 0.00201 N·m，跨预压差为 0%，比设定值高 0.5%，均低于原 5% 门槛。新接口扫描步长为 0.00001 N·m；表中是测得的起动档位。0.002 N·m 是试验值，不是生产标定值。

旧接口的 18 个条件与官方 3.0.3 的 **`evidence/baseline-pgs/results.json`** 完全一致。文件名含 `baseline-minimal-final` 的先导结果属于另一求解器条件，不能用来替代 PGS 对照。独立评分初版的错选记录保留为 `review-summary-initial-baseline-selection.json`；纠正数据来源后，最终独立评分通过，无需改变物理参数或重跑物理实验。

### RoboTwin 与官方 3.0.3 的差异

本次最终 wheel 的新 reset 与保存的官方 3.0.3 同任务、同 seed 基线比较：actor 数均为 5；38 维机器人 qpos 最大绝对差为 `1.454282028e-9`；两方块位置差为 0 m；14 维 action vector 一致；四路 RGB 均为 240×320×3、uint8，范围有效。不要求逐像素一致，也不把运行耗时差解释为性能提升。

本次重新执行最终 wheel 的 reset，补齐了原报告只按 CPU/渲染二进制哈希复用先前 reset 的证据边界。官方 3.0.3 基线仍沿用已保存原始数据，本次没有再次安装和运行官方版本。

## 通过范围及保留项

- 通过的是第一阶段引擎可行性：固定 effort 摩擦在该最小模型中不受 click 近似预压影响，量纲和生命周期正确，CPU/加载器/GPU/renderer 边界可运行。
- 生产加载器仍使用旧摩擦系数；本次没有把测试值写入资产。完整手柄在默认 TGS 下的阈值、圆锥、单点外力和冻结接触套件仍需后续验收。12 个求解器对照点不能替代完整扫描。
- GPU 验收覆盖 runtime、初始化、状态和施力通道；没有覆盖 GPU 上的完整预压摩擦扫描、复杂接触、多场景及旧版部分 indices API 等价性。
- wheel 仅验收 Python 3.10 / Linux x86_64 / glibc ≥ 2.35，PhysX GPU 编译目标为 sm89/compute89；没有验收其他 GPU 架构或更低驱动版本。不能据此作为通用发行包。
- 保留原报告中的接口兼容差异：已移除的 drive 模式、GPU 合并操作别名和部分 indices 重载。没有进行完整 RoboTwin 任务轨迹、策略或 RL 评估。
- 原先重装与冒烟重叠时发生过 Bus error，串行重跑通过支持并行替换库是候选原因，但尚未通过单变量复现实验确认。此次无重装、独立串行测试通过，也不能据此断言该历史错误的唯一原因。

## 证据与复现

本次输出位于 `build/acceptance/sapien_port_review_20261107/`：

- `cpu/results.json`、`cpu.log`：36 个起动条件、24 个量纲条件及生命周期。
- `solver-comparison.json`：12 点 PGS/TGS 对照。
- `xbox.json`、`xbox.log`：手柄加载及信号往返。
- `remote/`：本次 GPU/reset 原始 JSON、日志、退出码和执行前后 GPU 进程记录。
- `installed_wheel_audit.json`、`source-and-package-audit.json`：安装载荷、源码和 wheel 内部清单复核。
- `review-summary.json`：最终独立评分；`receipt.json`：验收时间、wheel 和执行脚本摘要。

CPU 原始实验复现使用交付目录的 `concon/scripts/minimal_friction.py --output <新目录>`；手柄使用同目录 `smoke_xbox.py`，并将资源根指向自己的资源副本。GPU/reset 使用同目录既有脚本及独立环境，设备由调用方明确选择。只重新评分已保存的本次结果：

```sh
python3 tests/acceptance/robotwin/sapien_port_review.py \
  --run build/acceptance/sapien_port_review_20261107 \
  --evidence build/experiments/stick_click_threshold/sapien_port_a1/evidence
```

本次新增验收评分脚本和本文，未改变生产源码、物理参数、已保存的原始交付结果或其他工作区；未提交、push 或发布。
