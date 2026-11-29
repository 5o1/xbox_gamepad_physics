# v0.5.0 发布与安装包验收

负责人 2026-11-30 要求发布新版本（“发布新版本”）。版本号定为 0.5.0（次版本号升级）：信号契约 v2 对消费者不兼容，默认资产也已改变。本轮在 `release/v0.5.0` 准备发布：主 wheel、输入 zip、`SHA256SUMS` 和英文发布说明。未推送，未打 tag，也未创建 Release。

| 产物 | SHA256 |
|---|---|
| `xbox_gamepad_physics-0.5.0-py3-none-any.whl` | `81943b79a981070bc760ede15dec7f8ea8180355ce421442dcfd46fc61e9378d` |
| `xbox_gamepad_physics-resources-0.5.0.zip`（100 个文件） | `bb9b6e93c8a6014f6422fe2ff66ae511730af888ea86f7e952df5fa518911bad` |

RoboTwin 引擎是 5o1/SAPIEN fork Release 的 `3.0.3+concon.physx5.6.1.a5`（wheel SHA256 `a1ab63c5…`），由 `robotwin` extra 按固定直链与哈希安装，不再作为本项目 Release 附件。

## 本次变化

- **信号契约 `sdl3-gamepad-core-v2`。**
  - 轴保持连续；全部数字通道（ABXY、View/Menu/Guide、L3/R3、LB/RB、D-pad 各方向）只取 0 或 1。
  - 通道在归一化行程达到 `r_on` 时闭合。`r_on` 取注册弹片曲线中突跳段的中点：橡胶罩与轻触按键为 0.55，D-pad 为 0.575；L3/R3 沿用线性模型和 0.55。
  - 原始行程经 `encode_travel()` / `travel()` 读取。冻结评分读取的是这一行程，所以评分口径与 v1 连续。
- **默认资产。**
  - 默认使用负责人批准的修正外壳链（R7）：`corrected_source` 2026-11-29-cc244bab、`shell_textures` 2026-11-29-0af89466、`static_visual` 2026-11-29-eacb24fb、`visual_meshbase` 2026-11-29-ea4822b0、`collision_meshbase` 2026-11-29-75f96604、`collision_coacd` 2026-11-29-cc64654c。
  - 质量改由碰撞体积推导：摇杆 −2.7%/−3.6%，扳机 +6.0%，B −1.4%。
  - 输入 zip 打包解析器选中的全部资源。
- **RoboTwin 弹片按键。**
  - a5 的 CPU 场景由 C++ 区间门自动运行四态继电器；松开时驱动沿参考卸载曲线分级下降（松开阶梯）。
  - 没有步前钩子时（a2/a3/a4、上游 SAPIEN）以及在 GPU PhysX 上，翻转模型默认关闭，按键保持生产线性驱动。CPU 场景可用 `enable_snap(manual=True)` 加每步 `update_snap(scene)` 显式开启。
- **其他。**
  - 关节速度上限取消（null，并写明原因）。
  - T4 探针 v2（`ruling20_sdf303_v2`，由隐式求解器驱动探针）作为可选套件加入，冻结评分仍用 v1。
  - viewer 跟随所选资产版本。
  - 新增 Linux 虚拟系统手柄（`vdev`）；并入 main 的 uinput 修复（`0015739`，力反馈应答在设备存续期间保持有效），所有者真机内核检查 188/0/0。

## 干净构建

- **方法。** 构建环境为全新环境，setuptools 83.0.0，与 v0.4.3 相同。在发布提交 `edf5bd6` 的 `git archive` 副本中依次运行 `scripts/package_release_resources.py` 和 `python -m build --wheel --no-isolation`。
- **与首次构建的差异。** 首次构建（`0168168`）之后并入了 vdev 修复。两个 wheel 只有 `vdev/linux_uinput.py`、资源锁和 `RECORD` 不同；两个 zip 的 100 个成员逐字节相同，只有 zip 元数据（时间戳）不同，所以归档 SHA256 改变。RoboTwin 与 MuJoCo 代码逐字节相同。
- **锁文件。** wheel 内的 `_resource_lock.json` 与输入 zip 一致：版本 0.5.0，URL 指向 `v0.5.0` Release，SHA256 同上，100 个文件。
- **打包审核。** 结果见 [packaging_audit.json](packaging_audit.json)。
  - 210 个包文件逐项等于源码；没有缺失或多余文件。
  - `setup.py` 镜像检查全部通过。
  - v0.4.2 的 17 个旧残留文件都不在 wheel 中。
  - 审核的总判定为 false，唯一原因是一条为 v0.4.3 写的条件：“Isaac 模块逐字节等于 v0.4.2 tag”。本版本有意修改了 `isaac/articulation.py` 和 `isaac/builder.py`（`1a4b52e`，取消速度上限），这条条件不再适用。

## 全新安装（CPU 交付节点）

- **环境。** RoboTwin（`[build,robotwin]`）与 MuJoCo（`[build,mujoco]`）各用一个新环境，按用户方式从 Release 直链安装引擎，`pip check` 无问题。
- **资源。** 资源用安装包的 `build-resources --archive … --offline` 从输入 zip 重新生成。
- **身份核对。** 最终 wheel 安装后的 210 个包文件逐项等于 wheel；没有源码遮蔽；QA 目录只含 tests/references。

### 场景配置（负责人 2026-11-30：“按生产配置建场景”）

此前所有冻结 RoboTwin 运行都以继承的 PhysX 配置建场景，`enable_external_forces_every_iteration` 为关；生产配置要求开。外力选项关闭时，点击预压（−7.4 N）每步只施加一次冲量，在 4 ms 下使探针在 L3/R3 止点处振荡。本版本在 `tests/acceptance/robotwin/data/scene_configurations.json` 登记了两种运行配置，判据与阈值不变：

- `production`（默认）：TGS，外力选项开（来自 `recommended_scene_config(dt)`，仅在建场景时设置）。
- `physx_default`：此前所有运行的配置，保留用于复现历史。

### 生产配置（外力选项开，最终 wheel）

| 时间步长 | T1 | T2 | 圆锥 | T3v2 | T4 v1 | T4 探针 v2 |
|---|---|---|---|---|---|---|
| 1 ms | 6/6 | 12/12 | 6/6 | 10/10 | 25/26（Pair） | 25/26（Pair） |
| 4 ms | 6/6 | 12/12 | 6/6 | 10/10 | 25/26（Pair） | 25/26（Pair） |

每个用例的场景读回都是 TGS 且外力选项开，没有冻结基线用例退化。

### 外力选项关（与 v0.4.3 逐例对比）

同一节点同时用 v0.4.3 发布环境、v0.4.3 资源和 v0.4.3 的 QA 目录复跑，逐例对比。

| 后端 | 协议 | v0.4.3 | v0.5.0 | 逐例变化 |
|---|---|---|---|---|
| RoboTwin | 1 ms：T1/T2/圆锥/T3v2/T4 | 6/12/6/10/25（Pair） | 6/12/5/10/25（Pair） | 仅圆锥右摇杆 +Y |
| RoboTwin | 4 ms：T1/T2/圆锥/T3v2/T4 | 6/12/6/10/23（Pair/L3/R3） | 6/12/6/10/23（Pair/L3/R3） | 无 |
| MuJoCo | 冻结 26 例（外层时钟 4 ms，物理步长 ≤0.5 ms） | 25/26（Pair） | 25/26（Pair） | 无 |

- **圆锥右摇杆 +Y。** 外力选项关时稳态角 22.898°，界限 22.9°。这是修正外壳质量带来的约 −0.002° 变化，负责人 2026-11-29 已接受；生产配置下该例通过。
- **复现。** 以 `physx_default` 在最终 wheel 上重跑，v1 各套件与探针 v2 在 1 ms 和 4 ms 的逐例记录与首次运行完全相同。
- **T4 探针 v2（外力选项关）。** RoboTwin 1 ms 25/26（Pair），4 ms 23/26（Pair/L3/R3）；MuJoCo 25/26（Pair）。
- **MuJoCo。** 物理步长上限为 0.5 ms，不适用“1 ms 物理步长”；MuJoCo 没有对应的外力选项。

## 干净用户流程（GPU 节点）

- **安装。** 在全新环境中按 README 的步骤操作：`pip install "wheel[build,robotwin]"`（引擎来自 fork Release 直链），`pip check`，再按 README 加装 `[example]`。
- **资源与诊断。** 运行 `build-resources --archive … --offline`。`doctor` 在设置资源目录前退出码为 1（提示设置 `XBOX_GAMEPAD_PHYSICS_RESOURCES`），设置后为 0。
- **示例。** 用 `example export` 导出示例：
  - smoke 示例通过（20 关节、21 个通道端点、往返误差 6.2e-9）；
  - render-review 示例在 GPU 上渲染出帧。
- **继电器。** 通过公开接口 `create_scene` + `load_into_scene` 检查：
  - SAPIEN a5 的区间门生效，12 个弹片关节均为 `"snap"`，没有警告；
  - 在 1 ms 和 4 ms 下，A 与 LB 按下再松开，状态依次为 released → pressing → pressed → releasing → released，信号只有一次 0→1 和一次 1→0。
- **viewer。** 安装包 viewer（`create_viewer_server` 与命令行 `xbox-gamepad-physics viewer` 两种方式）：
  - 解析到修正外壳，侧栏参考图的 SHA256 等于 `approved_render.json` 的 `current_reference`；
  - Cycles 在批准机位渲染出 1600×900 帧，目视与 R7 参考图一致。

## 回归

在 GPU 节点用全新开发环境运行发布提交的 `scripts/run_regression.py fast`。环境包含 SAPIEN a5、MuJoCo fork，以及 build/example/teleop/maintainer extra；由于节点 DNS 返回假 IP，`npm ci` 无法完成，但测试不读取 `node_modules`。

- **unittest：** 621 项（发布提交 `edf5bd6`），551 通过，68 跳过，2 失败。MuJoCo pytest 33/33，Node 35/35。
- **失败：** 两项均为场景注入门（default 与 rt 着色器），属于既有问题，见下节。
- **跳过：** 原因逐项列在 [validation.json](validation.json)：
  - 26 项需要历史 checkout 归档；
  - 28 项是需要节点生成产物或 Blender 路径的阶段审计；
  - 4 项需要可选的 torch；
  - 3 项需要私有资源副本；
  - 2 项只适用于没有步前钩子的引擎；
  - 其余 5 项：uinput 设备、Playwright、Git 元数据和两个已退役的边界。

第一次运行时开发环境缺少 maintainer extra，外壳修正与纹理相关的 24 项因缺少 scipy 报错。补装 scipy、CoACD 和 Rtree 后，这些模块都能导入，没有错误：其中 26 个用例通过，其余因需要节点生成产物而跳过（已计入上面的跳过项）。结果以第二次运行为准。

## 私有信息扫描

用提交扫描器的私有模式扫描每个发布附件；wheel 和 zip 都解包逐文件扫描，并同时扫描原始字节。

- **文本。** 没有私有字符串命中。
- **二进制命中。** 共 7 处，全部来自同一个 3 字符模式：4 处在解包文件中，即纹理 `specular_intensity.png` 的压缩像素字节，以及嵌有同一张 PNG 的三个 GLB；3 处在 zip 原始字节的压缩成员数据中，没有成员文件名命中。命中前后都是非文本字节，属于偶然字节匹配，不是文本。
- **人工复核项**都已随 v0.4.3 发布过：
  - 下载溯源记录中的公网 IP 与 DoH 解析器；
  - `127.0.0.1` / `0.0.0.0`；
  - 一个仓库相对路径。

## 已知问题与边界

- **RoboTwin。** 生产配置下冻结 T4 仅 Pair 失败（1 ms 和 4 ms）。外力选项关闭的场景（加载器发出 `SceneFlagWarning`）在 4 ms 还有 L3/R3 失败，1 ms 圆锥为 5/6（已接受）。点击预压与弹片模型需要 CPU PhysX。
- **SAPIEN 默认渲染系统。** `create_scene(render=False)` 和 smoke 示例仍会创建 SAPIEN 的默认渲染系统。在找不到渲染设备的主机上（例如 `CUDA_VISIBLE_DEVICES` 为空，或没有 Vulkan 驱动），SAPIEN 会段错误。v0.4.3 行为相同。只需物理时可用 `sapien.Scene([sapien.physx.PhysxCpuSystem()])`。
- **场景注入门。** `infrastructure.test_scene_injection` 过去因版本判断写死为 `"3.0.3"`，在所有 concon 引擎上都直接报错；本版本已修正该判断，测试从此真正运行，但结果为失败：
  - 设置与控制器以外的像素保持不变；
  - 场景中其他刚体的轨迹不再逐位相同，最大差 7.602；
  - 无论 a3/a4/a5、v0.4.3 还是 v0.5.0 代码、继电器是否挂接、是否开启 PhysX 增强确定性，最大差都相同，因此不是本版本引入的变化；
  - 差异来自不含手柄的对照场景：其中静置盒体从第 0 步起有约 0.0034 rad/s 的角速度。
  - 原因尚未查明，作为后续问题。
- **MuJoCo。** 冻结 T4 Pair 失败；尚无弹片模型。
- **Isaac（预览）。** 未用最终 wheel 重跑。发布前 main（不写关节速度上限、v1 探针、4 ms、外力选项为 Isaac 默认关闭）上冻结套件为 23/26，失败 Guide、Pair、L3（L3 不再卡住，但在限位处抖动）；探针 v2 为 24/26。打开外力选项后抽测的 8 例（含 Guide、L3、R3）全部通过，该配置下的完整 Isaac 套件待跑。v0.4.3 的历史结果为 23/26（Guide/Pair/R3）。
- **全部后端。** 硬件标定、任意载荷接触就绪与强化学习资格均未建立。

## 证据

- [packaging_audit.json](packaging_audit.json)：干净 wheel 审核。
- [validation.json](validation.json)：逐例对比、身份核对、用户流程、继电器、viewer、回归与扫描的汇总。节点路径以占位符代替。
