# v0.5.1 发布准备与验收

## 剩余失败及未完成项

- RoboTwin 生产配置的四组 T4 均为 25/26，失败 Pair。4 ms 历史配置下，T4 v1 有 Pair、L3、R3 三例失败，T4 v2 有 L3、R3 两例失败。
- 快速回归的两个场景注入子例符合裁定 V-2。其余测试没有失败或错误。
- Isaac 工作站 GPU 仍由其他作业占用。其他套件结束时，四组冻结套件各执行 0/26，2 mm Pair 诊断执行 0/1。发布队列可恢复，原诊断队列未改动。

## 快速回归与裁定 V-2

未修改的 `scripts/run_regression.py fast` 在 unittest 阶段以退出码 1 结束。仅 `infrastructure.test_scene_injection.SceneInjectionTest.test_existing_scene_is_preserved` 的 `default` 和 `rt` 两个子例失败。两条堆栈均显示 `self.assertTrue(result["physics_exact"], result)` 与 `AssertionError: False is not true`，且 `physics_exact` 为假。设置一致，其他刚体的 80 步轨迹与未插入手柄的对照场景不逐位相同，最大绝对差为 7.602058410644531。v0.5.0（a5）和 v0.4.3（a3）的历史记录均有同一差值。根据裁定 V-2，两个既有失败获豁免。无其他失败或错误。

unittest 共执行 633 个方法，其中 565 个通过，67 个跳过，1 个方法含上述两个失败子例。按 v0.5.0 从总数扣除两个失败子例的展示口径为 564 通过、67 跳过、2 个失败子例。因回归脚本在 unittest 非零退出后返回，后续两个原命令单独执行。MuJoCo pytest 33/33，Node 35/35。见 [验收状态](validation.json)。

## 私有信息扫描

资源 ZIP 的 7 处模式 5 二进制命中按裁定 V-1 归为误报。解包成员中的 4 处位于一张 PNG 的压缩像素和嵌入该图的 3 个 GLB 中。四个成员的解压数据和压缩流经逐字节对比均与 v0.5.0 相同。ZIP 原始字节的 3 处行偏移统一增加 165，从 10625、34360、112276 移至 10790、34525、112441。v0.5.0 扫描记录的 `binary_hits_triage` 已解释同一组二进制匹配。wheel、发布说明及候选制品提交范围无其他精确命中。任何额外精确命中仍触发停止。

## 候选制品和改动

构建提交为 `018b6b9f31aab39f0a6eb4786dc68a4c65e53545`。在 CPU 节点以 Git 归档和新建 Python 3.10 环境打包，运行 `python -m build --wheel --no-isolation`。wheel 的资源锁与生成文件、v0.5.1 ZIP 下载地址和 SHA-256 一致。ZIP 的 100 个成员均通过 CRC 检查，两个制品均通过 SHA-256 核对。

以审核过的 `46d700d` 为基线：

- `2bf27e3`：Pair 按压轴符号由几何决定，按压朝内。v0.5.0 的作者动画给出的方向朝外。
- `5000243`、`fe2f9e7`：从外壳和前面板碰撞底模扣除 Guide 从静止到 0.725 mm 全行程的扫掠体，在行程底端闭合。碰撞底模固定为 `2026-11-30-d4b81d4e`，CoACD 固定为 `2026-11-30-dde5f768`，影响后端生成的 SDF 与 CoACD 碰撞资源。渲染网格不变。`f46660d` 强制纳入曾被忽略的 OBJ 文件，并添加了版本清单中每个文件在检出目录存在的测试。
- `46d700d`：资源已是最新时无需加锁或写入，只有重建路径加锁。RoboTwin 的 `handle.scene_flags.enable_tgs` 读自 `physx_system.config`。

RoboTwin a5 和 MuJoCo fork 均在全新环境安装并离线构建资源。Isaac 仅安装到私有目标目录，用匹配 ZIP 离线构建公共资源。三个安装的 212 个包文件各自全量比对通过。历史 wheel 审核脚本以 v0.4.2 为基线，既要求已移除的历史残留文件，也要求 Isaac 与 v0.4.2 源码完全一致。v0.5.1 与 v0.5.0 的 Isaac wheel 文件逐字节一致。见 [打包记录](packaging_audit.json)。

## 冻结验收和逐例对照

| 后端和配置 | 步长 | 套件 | 通过 / 执行 |
| --- | --- | --- | --- |
| RoboTwin CPU 生产 | 1 ms、4 ms | T1、T2、圆锥、T3v2 | 两个步长均为 6/6、12/12、6/6、10/10 |
| RoboTwin CPU 生产 | 1 ms、4 ms | T4 v1、v2 | 四组均为 25/26，失败 Pair |
| RoboTwin CPU `physx_default` | 4 ms | T1、T2、圆锥、T3v2 | 6/6、12/12、6/6、10/10 |
| RoboTwin CPU `physx_default` | 4 ms | T4 v1 | 23/26，失败 Pair、L3、R3 |
| RoboTwin CPU `physx_default` | 4 ms | T4 v2 | 24/26，失败 L3、R3 |
| MuJoCo CPU | 外层 4 ms | T4 v1 | 26/26，Pair 由失败转通过 |
| MuJoCo CPU | 外层 4 ms | T4 v2 | 单次全量重跑 26/26，Pair 由失败转通过 |
| Isaac GPU 生产 | 1 ms、4 ms | T4 v1、v2 | 工作站 GPU 被占用，四组各执行 0/26 |

RoboTwin 生产配置的冻结 4 mm 半径探针在两个步长下均与外壳发生非零冲量接触。2 mm 半径探针的独立诊断没有外壳冲量，两个步长均通过。4 ms 历史配置的 v2 Pair 保持信号最低值从 0.0 升至 0.960，转为通过。MuJoCo v1、v2 的 Pair 保持信号最低值从 0.0 分别升至 0.984、0.993。v2 从第一例开始单次执行 26 例，首次中止的 8 例单独保留。已完成的 RoboTwin 和 MuJoCo 中，Guide 的冻结最低保持信号和阈值余量与 v0.5.0 相同。MuJoCo 两组套件中，Pair 和 Guide 之外各有 24 例的指标变化，通过结论相同；最小保持信号变化最大的分别是 v1 的 `left_y_pos`（+0.000738）与 v2 的 `right_y_neg`（+0.002428）。见 [验收状态](validation.json)。

## Isaac 预览的 4 ms 限制

v0.5.0 在每轮施加外力的场景中只抽查 8 例。后续诊断的生产 GPU T4 v1 在 1 ms 为 26/26，在 4 ms 为 20/26，失败为 Pair 和 5 个摇杆偏转方向。4 ms 的 Pair 原因尚未查明，诊断中 GPU 与 CPU 的目标信号最低值分别为 0.659 和 0.771。

在 GPU PhysX 的 4 ms 生产场景中，推到限位的摇杆比原生锥限位约提前 6.8 mrad 停住。CPU 或关闭逐轮外力时约为 3.3 mrad，1 ms 时约为 0.4 mrad。满偏信号约 0.976–0.981，低于约 0.99 的对照值。杆体静止时，关节仍报告 4–8 rad/s。达不到冻结规则的 0.98 停止目标时，探针继续加力，指令力最高达到 16 N，探针滑过摇杆帽，导致相应用例失败。

由对照试验推断，迭代 TGS 使闭环关节的硬锥限位提前停止。GPU 每轮施加外力时，作为关节力施加在锥锚点连杆上的摇杆点击预载将差距约增至两倍。在无探针的恒力矩复现中，去掉该预载后，差距降至约 3.3 mrad。具体的 GPU 代码行尚未定位。诊断未找到 PhysX 5.13 及以前版本修复此问题的记录。负责人决定保留 Isaac 实现，建议使用 1 ms 物理步长。
