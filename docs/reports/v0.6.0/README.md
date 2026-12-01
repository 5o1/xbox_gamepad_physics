# v0.6.0 发布准备与验收

**历史验收停止记录。** 历史改写前的私有信息扫描在制品和截至原打包提交 `0e4fca2` 的 38 个提交中命中 51 处。输入 ZIP 有 7 处，提交差异有 44 处。当时已停止在运行的验收任务。裁定 4 已批准从改写后的历史重新构建，并按制品字节对比结果执行后续验收。

## 发布内容

| 合并提交 | 变化 |
| --- | --- |
| `579283d` | `collision_meshbase` 直接从 `static_visual` 派生，与 `visual_meshbase` 同级。五项输入版本变化见下表。 |
| `f910a93` | Linux x86_64 的 Python 3.10/3.11 改用官方 PyPI MuJoCo 3.17.0，固定 wheel 的 SHA-256。该版本包含上游网格 SDF 符号修复。 |
| `c214908` | Isaac 预览改用外部 Python 3.12、Isaac Sim 6.2.0、Isaac Lab 3.0.0 和兼容 PyTorch，NVIDIA Linux 驱动测试基线为 595.58.03。5.1 / 2.3.2 路径保留在 v0.5.1。 |
| `f7934b8` | 采用 T1 路线，`robotwin` 固定 5o1/SAPIEN 的 `3.1.0.dev0+concon.physx5.11.a6`。引擎基于 SAPIEN dev 与 PhysX 5.11，支持 Linux x86_64 / glibc ≥ 2.35 上的 CPython 3.11/3.12。Python 3.10 下 pip 可安装主包，`robotwin` extra 不会安装 SAPIEN。 |
| `8528553` | 任一非有限轨迹值会产生 `numerical_divergence`。严格 JSON 用 null 保存非有限值，并用 `nonfinite_fields` 记录路径。含检出模式修正及 `a2e93a7` 的 Lab 3.0 验收适配。 |
| `5a289e2` | RoboTwin GPU 原生加载、批量 handle、批量弹片继电器、CUDA 渲染及 GPU 冻结验收执行器。每迭代外力开启时，在插入场景前创建原生 mimic。a6 CUDA 相机组仅支持光栅化。 |
| `9dcd478`、`0211942` | a6 相机可逐个启用 ABXY 浮雕。负责人选定 2.0 mm 厚度，证据记录仅用于渲染。 |

| 输入 | v0.5.1 | v0.6.0 候选 |
| --- | --- | --- |
| `collision_meshbase` | `2026-11-30-d4b81d4e` | `2026-11-30-161cfbdf` |
| `collision_coacd` | `2026-11-30-dde5f768` | `2026-11-30-54b5d3fc` |
| `shell_textures` | `2026-11-29-0af89466` | `2026-11-30-8dc2e8ea` |
| `static_visual` | `2026-11-29-eacb24fb` | `2026-11-30-d5292ffb` |
| `visual_meshbase` | `2026-11-29-ea4822b0` | `2026-11-30-7d1e335c` |

解耦合并的复核表明这五项输入的网格与纹理载荷逐字节一致，版本和溯源文件随依赖关系更新。已有 v0.5.1 资源根须用 v0.6.0 的 wheel 与匹配 ZIP 重建。Git blob 逐项比较确认没有新增、删除或变化的几何与纹理载荷。变化的伴随文件如下。

| 输入 | 字节相同的文件数 | 字节变化的伴随文件 |
| --- | ---: | --- |
| `collision_meshbase` | 18 | README、生成配方、清单、版本 |
| `collision_coacd` | 19 | 生成配方、版本 |
| `shell_textures` | 8 | 生成配方、版本 |
| `static_visual` | 17 | README、生成配方、资产清单、版本 |
| `visual_meshbase` | 3 | 生成配方、清单、版本 |

最终制品的逐项校验待执行。

## 已知限制与已有证据

- **Isaac 推荐 1 ms。** H-1 在 Sim 6.2 生产 GPU 场景复跑了四套冻结试验。1 ms 两版各通过 26/26。4 ms 的 v1 通过 19/26，Pair 和六个倾斜用例失败。v2 通过 20/26，`right_x_pos`、`right_x_neg`、`right_y_neg` 数值发散，`left_y_neg` 执行出错，Pair 与 `right_y_pos` 物理评分未通过。以上为历史基线。
- v0.5.1 接触诊断中，4 ms GPU 生产场景的摇杆比原生锥限位早停约 6.8 mrad，CPU 或关闭每迭代外力时差距约 3.3 mrad，1 ms 时约 0.4 mrad。满偏信号约 0.976–0.981，未达冻结探针的 0.98 停止阈值，v1 探针会施加最高 16 N 并可能滑过摇杆帽。对照支持如下推断：TGS 对闭环硬锥限位的迭代求解留下基础差距，每迭代施加锚点处的点击预载会增大差距。I-1、I-2 与 H-1 确认 6.2 仍有接触失败及数值发散。6.2 尚未重跑早停差距和预载对照，发散的首个内部求解操作未定位。
- **RoboTwin Pair。** CPU 与 GPU 的冻结 4 mm 半径探针接触外壳。2 mm 半径用于单独诊断。A6 报告记录上游刚体主惯量下限为 1×10⁻⁶ kg·m²；PhysX 5.7 去掉位置钳制后，移动关节可在越界数微米处静止。
- **ABXY 内嵌字母。** 光栅阴影贴图保留原字形。RT 的 OIDN 降噪可能改变启用相机图像中其他物体的像素，斜视时外壳高光可能遮挡笔画。GPU 相机组仅支持光栅化。每次绑定对应一个手柄，相机或手柄重新加入场景后需重新绑定。[厚度证据](../../../references/xbox_one_s_abxy_letter_thickness.json)

## 最终制品验收与停止位置

改写前的候选在全新 CPU 环境由提交 `0e4fca2` 对应的原始 Git 归档构建。wheel 内 47 个 a6 模板和仅用于渲染的厚度记录与提交逐字节一致，生成的着色器包不在 wheel 内。输入 ZIP 共 100 项。wheel 中的资源锁对应 v0.6.0 下载地址与该 ZIP 的 SHA-256。RoboTwin、MuJoCo 和 Isaac 隔离安装的 264 个包文件逐项匹配，三个后端的离线资源准备通过。

唯一合并冲突在 `docs/robotwin_cap_letters.md`。合并保留了主线当前浮雕的边界，也保留了旧平面 R-8 测量作为历史记录。已确认的常规相机结果为光栅 Color、RT Color 与 Radiance 在斜视特写和全景的各次比较中均有 0 个变化像素，每次比较 1,440,000 个像素。

| 后端与配置 | 步长 | 冻结试验 | 已执行 / 通过 |
| --- | --- | --- | --- |
| RoboTwin CPU，生产 | 1 ms | T1、T2、锥限位、T3v2、T4 v1、T4 v2 | 6/6、12/12、6/6、10/10、26/25、26/25 |
| RoboTwin CPU，生产 | 4 ms | 同上 | 6/6、12/12、6/6、10/10、26/25、26/25 |
| RoboTwin CPU，PhysX 默认 | 4 ms | 同上 | 6/6、12/12、6/6、10/10、26/25、26/23 |
| RoboTwin GPU，N=1 | 1 ms | T1、T2、锥限位、T3v2 | 6/6、12/12、6/6、10/10 |
| RoboTwin GPU，N=1 | 1 ms | T4 v1、T4 v2 | 停止时 v1 完成 7/26 个用例，均通过。v2 尚未执行。 |
| RoboTwin GPU，N=1 | 4 ms | 六组 | 尚未执行 |
| RoboTwin GPU，N=64 | 1、4 ms | 六组 | 尚未执行 |
| MuJoCo CPU | 4 ms 外层，0.5 ms 原生 | T4 v1 | 26/26 |
| MuJoCo CPU | 同上 | T4 v2 | 停止时完成 24/26 个用例，均通过。 |
| Isaac GPU，生产 | 1 ms | T4 v1 | 启动 15 例，完成 14/26 个用例，均通过。 |
| Isaac GPU，生产 | 1 ms | T4 v2 | 尚未执行 |
| Isaac GPU，生产 | 4 ms | T4 v1、T4 v2 | 尚未执行 |
| RoboTwin CPU 与 Isaac GPU | RoboTwin 1、4 ms，Isaac 4 ms | Pair，半径 2 mm，单独诊断 | 尚未执行 |

RoboTwin CPU 的 172 个生产用例与 A6 和 P1 的判定完全一致。已记录的 41 个 GPU 单环境判定与本版 CPU 一致，已记录的 50 个 MuJoCo 判定与 M-2 一致。已完成的 14 个 Isaac 用例在 H-1 对照中判定和轨迹 SHA-256 完全一致。Isaac 右扳机主惯量读回误差存在约 2.65×10⁻²³ kg·m² 的差异。4 ms PhysX 默认配置相对 v0.5.1 有三个判定变化。v1 的 Pair 和 R3 通过，v2 的 Pair 未通过。该对照跨引擎版本，未隔离原因。

快速回归的检出模式和安装模式各运行 639 个 unittest 测试、跳过 64 项，均仅重现两个已知场景注入子测试失败。两种模式的 MuJoCo pytest 均为 33/33，Node 均为 35/35。wheel 审计的当前规则全部通过。历史 v0.4.3 脚本的两项要求与本版发布范围不符，分别是 Isaac 模块须与 v0.4.2 字节相同，以及须从旧 wheel 移除 v0.4.2 的历史残留。

私有信息门槛触发后，GPU、MuJoCo v2 和 Isaac 未完成的套件保持未完成状态。已完成的子集仅用于记录进度和逐例对照。4 ms Isaac 限制仍引用历史的完整试验。
