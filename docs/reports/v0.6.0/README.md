# v0.6.0 发布准备与验收

**当前状态。** 裁定 2 批准在合入主线 `1018bda` 后打包并复验。负责人选定 A+ 浮雕方案，厚度为 2.0 mm。本节记录发布候选的功能范围，最终制品结果将在验收后补录。

## 发布内容

| 合并提交 | 变化 |
| --- | --- |
| `579283d` | `collision_meshbase` 直接从 `static_visual` 派生，与 `visual_meshbase` 同级。五项输入版本变化见下表。 |
| `800436f` | Linux x86_64 的 Python 3.10/3.11 改用官方 PyPI MuJoCo 3.17.0，固定 wheel 的 SHA-256。该版本包含上游网格 SDF 符号修复。 |
| `2d823f1` | Isaac 预览改用外部 Python 3.12、Isaac Sim 6.2.0、Isaac Lab 3.0.0 和兼容 PyTorch，NVIDIA Linux 驱动测试基线为 595.58.03。5.1 / 2.3.2 路径保留在 v0.5.1。 |
| `eb5d43a` | 采用 T1 路线，`robotwin` 固定 5o1/SAPIEN 的 `3.1.0.dev0+concon.physx5.11.a6`。引擎基于 SAPIEN dev 与 PhysX 5.11，支持 Linux x86_64 / glibc ≥ 2.35 上的 CPython 3.11/3.12。Python 3.10 下 pip 可安装主包，`robotwin` extra 不会安装 SAPIEN。 |
| `96768dc` | 任一非有限轨迹值会产生 `numerical_divergence`。严格 JSON 用 null 保存非有限值，并用 `nonfinite_fields` 记录路径。含检出模式修正及 `15be0e7` 的 Lab 3.0 验收适配。 |
| `5cb14cb` | RoboTwin GPU 原生加载、批量 handle、批量弹片继电器、CUDA 渲染及 GPU 冻结验收执行器。每迭代外力开启时，在插入场景前创建原生 mimic。a6 CUDA 相机组仅支持光栅化。 |
| `b444e06`、`1018bda` | a6 相机可逐个启用 ABXY 浮雕。负责人选定 2.0 mm 厚度，证据记录仅用于渲染。 |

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

## 最终制品验收计划

| 后端和配置 | 冻结试验 | 步长 | 最终制品当前执行数 |
| --- | --- | --- | ---: |
| RoboTwin CPU，生产配置 | T1、T2、锥限位、T3v2、T4 v1、T4 v2 | 1、4 ms | 0 |
| RoboTwin CPU，PhysX 默认配置 | T1、T2、锥限位、T3v2、T4 v1、T4 v2 | 4 ms | 0 |
| RoboTwin GPU，N=1 与 N=64 | 同上六组，各环境逐例与 CPU 对照 | 1、4 ms | 0 |
| MuJoCo CPU | T4 v1、T4 v2 | 4 ms 冻结外层时钟 | 0 |
| Isaac GPU，生产配置 | T4 v1、T4 v2 | 1、4 ms | 0 |
| Isaac GPU，独立诊断 | Pair，半径 2 mm | 4 ms | 0 |

RoboTwin CPU 将与 A6 和 P1 a6 比较，GPU 将逐环境与本次 CPU 比较。MuJoCo 将与 M-2 比较。Isaac 将与 H-1 比较。完整验收还包括新环境安装、从 ZIP 离线构建、安装载荷逐文件核验、两种运行模式的快速回归、与 v0.5.1 的 wheel 审计和私有信息扫描。使用说明见 [RoboTwin GPU](../../robotwin_gpu.md)、[内嵌字母](../../robotwin_cap_letters.md) 和 [Isaac 预览](../../isaac_backend.md)。
