# 产品化计划：SAPIEN 每迭代外力标志位与弹片按键模型（计划，不在本阶段实现）

状态：计划稿，2026-11-22。负责人已决定采用生产配置（经主会话转达）。本研究分支只写计划；实现是本分支之后的单独阶段，每一步仍需负责人批准。

## 采用的配置

- SAPIEN 场景选项 `enable_external_forces_every_iteration=True`，由创建场景的一方显式打开。
- 迭代数策略不变：1 ms 10/1，4 ms 64/16。不提高迭代数，不加 L1a，CFM 保持默认。
- 证据：本目录 `README.md` 的"协议 v3"一节，包括 v3 通过表、采集台代价、机器人行为等价、冻结套件不回归。

## 默认值规则（负责人更正）

- 我们的 a4 fork 和上游 PR 中，这个场景选项的默认值都是 False。不发布默认值不同的 fork。
- l2dev1 开发 wheel 的默认值已经是 False（`experiments/robotwin/snap_prototype/l2_binding/sapien-l2-bindings.patch`）。a4 保持这一点。
- 由创建场景的一方打开：
  - RoboTwin fork：在场景配置中打开（另一个仓库，这里只列出）。
  - 采集台（dexhand_workstation）：在创建场景时打开（另一个仓库，这里只列出）。
  - Isaac：通过 `PhysxCfg.enable_external_forces_every_iteration` 打开。
- 本包的职责：
  - 写明要求、原因和 v3 证据；
  - 手柄被加载进未打开该选项的场景时，加载器给出清楚的警告，但不阻止加载（仓库规则：报告，不设门槛）；
  - 可选：提供一个返回推荐场景配置的小函数。

## 工作项

### 1. a4 正式构建，替换 l2dev1 开发 wheel

- 版本号形如 `3.0.3+concon.physx5.6.1.a4`。只包含标志位绑定和读回；不包含 cfm_scale（它的 PR 仍搁置，生产也不需要）。
- 按 a3 的锁定工具链和依赖配方构建，PhysX 补丁逐字节保持不变。
- 发布物：wheel、源码包、补丁、输入哈希、构建日志，与 a3 相同的发布结构。
- 验证：
  - 默认值为 False，且默认行为与 a3 一致（对照 B2 的方法）；
  - 打开后的读回为 True；
  - PGS 加该选项在创建场景前被拒绝；
  - RC1 单自由度平衡复现。

### 2. 加载器警告和文档（本仓库）

- `src/xbox_gamepad_physics/robotwin/loader.py`：`load_into_scene` 读取场景系统的选项读回。
  - 选项为 False 时，用 `warnings.warn` 发出警告，写明后果（TGS 外力时序导致的按键平衡误差）和打开方法。
  - wheel 没有这个读回（a3 或上游 3.0.3）时，也发出警告，说明无法确认。
  - 不阻止加载，也不修改场景。
- `handle.solver_policy` 旁边增加同样的只读记录，例如 `handle.scene_flags`，便于下游验证。
- 可选的小函数，例如 `recommended_scene_config(dt)`：返回 `enable_tgs=True`、`enable_external_forces_every_iteration=True` 和按步长的迭代数；只返回值，不自动应用。
- 文档：`docs/robotwin_backend.md`（中文）和 README（英文）写明要求、原因、证据路径，以及 Isaac 的对应设置。
- 测试放在 `tests/`：选项为 True、为 False、读回缺失三种情况的警告行为。

### 3. 其他仓库的改动（只列出，不在本仓库实现）

- RoboTwin fork：场景配置中打开该选项，依赖 a4 wheel。
- 采集台 dexhand_workstation：创建场景时打开；之后复跑 Phase 3 的 2a 行为等价检查。
- 两者都需要各自仓库的负责人批准和各自的验证。

### 4. 原生弹片模型

更新（2026-11-29）：负责人决定 D2 = d，继电器留在本包 Python 中，由 SAPIEN a5 的通用步前回调和 C++ 区间门驱动，不在 C++ 里实现 Relay。RoboTwin 部分已实现，并通过协议 v4（184 + 32，1 ms 与 4 ms），见 [RoboTwin 文档](../../robotwin_backend.md#弹片按键继电器sapien-a52026-11-29)。Isaac 与 MuJoCo 未开始；下面是原计划。

- SAPIEN：在 a4 的 C++ 里实现 Relay 和分支更新，替换现在每步 Python 更新驱动目标的做法。
  - 单步开销基准沿用 Phase 1：Python 每步约 7.2–7.6 µs，其中参数写入约 3.0–3.4 µs。
- Isaac：用 actuator 实现同一个弹片模型。
- MuJoCo：等 issue #3939 的维护者答复，在此之前不实现 L4。
- 三个后端都要用冻结协议（v3 判据）重新验收：184 个单点力用例加 32 个关节体指尖用例。

### 5. references 和策略证据

- `references/` 中新增或更新记录：
  - 场景选项要求，含来源、适用范围、版本（PhysX ≥ 5.4）、已知风险；
  - 风险包括 PhysX #607 的幻影关节力，以及标志位打开后入射关节力读数的问题；
  - 迭代数策略继续引用 v0.4.3 的证据。
- 弹片按键参数（T、Fp、两条分支）按现有证据格式登记；未知值保持 null，并写明原因。

### 6. 发布验证（与 v0.4.3 相同的流程）

- 全量回归 `scripts/run_regression.py fast`，跳过的测试要逐一列出。
- RoboTwin 冻结时间步套件 1 ms 和 4 ms，与 v0.4.3 逐用例对比。
- 采集台实时率检查（`tests/acceptance/robotwin/station_rtf.py`）。
- 公共资源交付检查；wheel、输入 zip 和 SHA256SUMS。
- 渲染外观不变，不需要用户重新确认渲染。

## 上游

- SAPIEN 标志位 PR：基于维护者的 PhysX 5.11 迁移分支 `upgrade/physx5.11-cpp-adapter`（上游 PR #308，草稿），默认值 False。本阶段只准备 PR，并留下由负责人运行的提交脚本；不由我提交。
- cfm_scale PR 和 PhysX 驱动响应 L4 issue 草稿：继续搁置。
- MuJoCo #3939：只读观察；维护者回复后转告负责人。

## 顺序和依赖

1. 先完成 a4 构建，再改加载器警告：警告依赖 a4 的读回接口。
2. 然后改 RoboTwin fork 和采集台。
3. 原生弹片模型可以与第 1–2 步并行设计，但验收要在 a4 上做。
4. 上游 PR 不阻塞上面任何一步；a4 不等上游合并。
