# RoboTwin backend 接入

## 安装与构建

当前 full_controls 使用 Linux x86_64、Python 3.11、glibc ≥ 2.35 和 SAPIEN
`3.1.0.dev0+concon.physx5.11.a6`（上游 dev `ac81a91`，PhysX 5.11）。
`robotwin` extra 固定使用 [5o1/SAPIEN 引擎 Release](https://github.com/5o1/SAPIEN/releases/tag/3.1.0.dev0-concon.physx5.11.a6) 的 wheel。
手动安装的 a2 至 a5 仍可加载原生角锥。a5 和 a6 的 CPU 场景自动运行弹片继电器；
不提供步前回调的引擎需要显式调用 `pad.enable_snap(manual=True)`，并在每步前调用 `update_snap(scene)`。
CPU 物理可与 GPU 渲染组合。

从 Release 取得 wheel、输入 zip 和 `SHA256SUMS`，安装 wheel 的 `[build,robotwin]`
依赖；不通过 PyPI 分发。

```sh
python3.11 -m pip install "./xbox_gamepad_physics-0.5.1-py3-none-any.whl[build,robotwin]"
python3.11 -m xbox_gamepad_physics build-resources \
  --archive ./xbox_gamepad_physics-resources-0.5.1.zip \
  --resources ./gamepad_resources --offline
export XBOX_GAMEPAD_PHYSICS_RESOURCES="$PWD/gamepad_resources"
```

wheel 自带 DAG、生成器与小证据；输入 zip 保存原 GLB、冻结 static visual、visual_meshbase、collision meshbase、
v0.2.0 CoACD 和批准的 Cycles 场景及其必要归属。首次使用在用户资源目录生成运动学、
运动契约、视觉、URDF/manifest 与 SDF 网格，基础构建不需要 Blender，不运行 CoACD。
第二次检查缓存，缺失或过期时只重建相关下游。环境变量目录同样执行 prepare。
完整导入和维护者说明见 [`importing.md`](importing.md)。

### 上游刚体惯量下限

SAPIEN 3.1.0 dev 从 PR #308 起将刚体惯量张量的每个主轴分量限制在至少
`1e-6 kg·m²`。冻结 T4 和 v2 探针球请求各轴 `3.2e-7 kg·m²`，a6 中实际使用
各轴 `1e-6 kg·m²`，a2 至 a5 则读回请求值。v2 构造测试对独立刚体设置跨越下限
的三个惯量分量，先检测引擎是否实施该下限，再按引擎语义校验探针球读回。
冻结夹具与评分阈值保持原值，运行回执通过 `sphere_inertia` 记录实际值。
[上游 PR #308](https://github.com/haosulab/SAPIEN/pull/308) ·
[上游惯量设置源码](https://github.com/haosulab/SAPIEN/blob/ac81a9188b94ad99a3d6b599dce09e5e3374bfbb/src/physx/rigid_component.cpp#L131)

本包同时包含 MuJoCo 后端和 Isaac 预览；本文只说明 RoboTwin/SAPIEN。其他入口见 [MuJoCo](mujoco_backend.md) 与 [Isaac 预览](isaac_backend.md)。三个后端的加载、外观、接触验收与硬件标定分别表述。

SAPIEN a5 GPU 物理的批量接口、弹片继电器与验收方案见 [RoboTwin GPU 物理设计](robotwin_gpu.md)。

## 接口边界

RoboTwin backend 的正式入口是：

```python
from xbox_gamepad_physics.robotwin import load_into_scene

gamepad = load_into_scene(
    scene=task.scene,
    pose=gamepad_pose,
    fixed_root=True,
    profile="full_controls",
)
```

包内代码不导入 RoboTwin 的任务模块，也不修改任务注册表。它只依赖调用时传入的
SAPIEN scene。`GamepadState`、通道 mask 和信号映射位于后端无关的公共层；返回的
`XboxOneSArticulation` 提供具名关节访问、状态读写和 drive target 接口。

资源目录中的网格和 URDF 是内部构建产物。直接导入会绕过外观材质、SDF 配置与信号映射；
应使用 `load_into_scene`。英文完整接入指引见 `xbox-gamepad-physics guide`，环境、资源与
安装依赖见上面的 extras；场景建好后可调用公开的
`diagnose_scene(scene)`，它只报告、不修改场景，并识别直接导入和 SDF 配平面等常见错误。

新建实验台使用公开的 `xbox_gamepad_physics.robotwin.create_scene`；下游不要导入内部
`examples` 模块。默认光栅渲染即可显示 ABXY 字样。复现审查图时才显式调用公开的
`apply_review_rendering`：它修改 SAPIEN **全局**相机着色器和光追设置，会影响所有相机，
不适合作为向已有实验台注入手柄的隐式步骤。`load_into_scene` 不选择全局渲染设置。

加载器保留碰撞 `groups[0]`、`groups[1]`，占用 `groups[2]` 的 bit31
（`0x80000000`）并设置 `groups[3]=0x5842`，用于屏蔽手柄内部碰撞。
调用方若给其他对象复用同一 bit 和标识，会产生接触过滤冲突，须检查自己的分组分配。

## 位姿所有权

`pose` 完全由调用者决定，表示 `controller_body` 根 link 在调用者场景坐标系中的位姿。
可以传入 `sapien.Pose`，也可以传入米制的
`[x, y, z, qw, qx, qy, qz]`。包内不提供桌面位置、治具变换或机械臂基座变换的默认值。
`fixed_root` 同样由任务选择。

## RoboTwin 生命周期

RoboTwin `ea8b21121ebb3cd201ff5b3fe361944ac94eda3f` 的 `Base_Task._init_task_env_()`
依次创建 scene、桌面、机器人和相机，然后调用任务的 `load_actors()`。因此任务应在
`load_actors()` 中加载手柄，并把返回 handle 保存为实例成员。每次 `setup_demo()` 创建
新 scene 时会得到新的 handle。

真实任务生命周期探针见
[`experiments/robotwin/robotwin_gamepad_asset_probe.py`](../experiments/robotwin/robotwin_gamepad_asset_probe.py)。
它用于实验性接入检查，不定义机械臂动作、奖励或训练逻辑。下游用户示例见 [`examples/robotwin/README.md`](../examples/robotwin/README.md)。

## 原生目录复制

`install-robotwin` 仅用于需要 `assets/objects/xbox_one_s` 文件布局的工具。复制资源不会
注册 RoboTwin 任务，也不会建立 `GamepadState` 映射。常规任务接入直接使用 Python
公共接口即可。

## 当前验收边界

仓库测试覆盖直接 SAPIEN scene、带 `.scene` 的任务对象、具名关节绑定、数值位姿格式、
drive 配置以及状态往返。固定 RoboTwin 源码上的消费端检查入口是：

```sh
python scripts/validate_robotwin_task_integration.py \
  --robotwin-root /path/to/RoboTwin \
  --pose 0 0 0.8 1 0 0 0 \
  --output /tmp/xbox-robotwin-task.json
```

该检查按正常 `Base_Task` 初始化顺序创建桌面、机器人、相机和手柄，只执行状态往返与十个
仿真步。2026-10-09 在 RoboTwin
`ea8b21121ebb3cd201ff5b3fe361944ac94eda3f` 上执行通过：20 个活动关节、21 个可用游戏通道，
四个并发输入的最大往返误差低于 `1.3e-8`。场景同时包含 ALOHA 双臂 articulation 和手柄
articulation；第二次 `setup_demo()` 会重建 scene/handle，并从中立手柄状态开始。记录见
[`references/robotwin_backend_validation.json`](../references/robotwin_backend_validation.json)。

相机画面、机械臂接触和完整控件运动仍由用户逐项验收。

## 安装包中的 example、viewer 与 overlay（B3a）

这些入口直接使用 wheel 内实现和静态模块，不需要本项目检出、CDN 或首次 npm 下载。

```sh
python3.10 -m pip install "./xbox_gamepad_physics-0.4.2-py3-none-any.whl[example]"
xbox-gamepad-physics example export ./gamepad_example
python3.10 ./gamepad_example/run_robotwin.py --help
```

导出目录含一个薄入口和 `smoke_full_controls.yaml`、`render_review.yaml`。实际运行需用户自己的
SAPIEN 3.0.3/RoboTwin fork 环境及已准备资源；可加装 `[build,robotwin,example]`，先按资源导入
说明离线构建，再执行：

```sh
python3.10 ./gamepad_example/run_robotwin.py ./gamepad_example/smoke_full_controls.yaml --resources ./gamepad_resources
python3.10 ./gamepad_example/run_robotwin.py ./gamepad_example/render_review.yaml --resources ./gamepad_resources --output ./review_output
```

默认输出在用户 cwd 的 `build/runs/`，`--output` 可指定位置；记录包、SAPIEN 和资源版本。
Git 仅在代码来自检出且 Git 可用时记录，缺 Git 不阻塞。渲染 example 沿用共享 RT 配置，
原生 SAPIEN 场景不强制提供 RoboTwin 根；已有平台调用可继续显式传 `scene.robotwin_root`。
真实加载、外观与交互验收留 B4。

```sh
xbox-gamepad-physics viewer --resources ./gamepad_resources --offline --blender /path/to/blender
xbox-gamepad-physics overlay
xbox-gamepad-physics overlay --trace-dir ./my_traces --port 8770
```

viewer 使用输入包的已审 `.blend`，Blender 4.5 可执行文件由用户通过 `--blender` 提供。
未提供 Blender 时，静态页面仍可打开，Cycles 请求明确返回 503 并说明缺少 Blender；
这不代表已有渲染画面。viewer 只准备同一 DAG 的运动学节点，基础静态服务不要求 SAPIEN。
UI、overlay、Three.js 所需模块及其 MIT/Unlicense 许可随 wheel 分发。参考 PNG 是模型派生资产，随输入 zip 分发并附 CC BY 4.0 归属；viewer 从资源根的 `inputs/assets/xbox_one_s/render/` 读取，缺图时原位置显示“缺少输入资源”，页面仍可使用。

overlay 默认打印带小型 canonical demo trace 的本地地址；demo 是合成示例，不冒充物理读回。
自有 trace 放到 `--trace-dir` 后，在打印地址中改成 `trace=/traces/<文件>.json&autoplay=1`。
显示阈值、连续幅值和上游信号映射均不改。

检出中的 `python3 run_robotwin.py ...`、`npm run viewer`、`npm run gamepad-overlay` 保留薄入口。
### 遥操作：默认单机，远程可选

首发目标是 Linux x86_64 + NVIDIA、Python 3.10、SAPIEN 3.0.3。安装本地 Release wheel 的
`[robotwin,teleop]` extras；teleop extra 同时包含离线资源构建所需的依赖。FFmpeg、NVIDIA
驱动和 Vulkan 是系统前置条件：FFmpeg 必须带 `h264_nvenc` 并能在所选 GPU 实际编码；
浏览器需要支持 H.264 WebCodecs 和 Pointer Lock。Node、Blender、SSH、WSL 都不是单机依赖。
夹爪使用**用户自己的 RoboTwin aloha-agilex** URDF、其引用的 mesh 和根 `LICENSE`，
路径为 `assets/embodiments/aloha-agilex/urdf/arx5_description_isaac.urdf`；这些外部资产不放入本包的 zip。

```sh
python3.10 -m pip install './xbox_gamepad_physics-0.4.2-py3-none-any.whl[robotwin,teleop]'
xbox-gamepad-physics build-resources --archive ./xbox_gamepad_physics-resources-0.4.2.zip --resources ./gamepad_resources --offline
xbox-gamepad-physics teleop --robotwin-root /path/to/RoboTwin --gpu 0 --resources ./gamepad_resources --output ./teleop_session --port 8775
```

默认 `--mode local`、仅监听 `127.0.0.1`，三个进程均使用当前 Python。
`--output` 为本次新目录；已有目录和端口冲突会明确拒绝，不结束占用者。等物理、渲染和首个编码帧
使 health 就绪后才打印 URL；`--open-browser` 可选。`--stream-python` 可选择已安装本 wheel 的
推流解释器，`--simulation-python` 可显式选择物理/渲染解释器；未覆盖的解释器保持当前 Python。
单机入口不读取 `configs/local/`。`--render-candidate rt|raster` 和 `--collision sdf|coacd` 可选，默认沿用 rt/SDF。

远程机器应预装同一个 wheel 和资源。用用户自己的 OpenSSH alias 即可创建 localhost 隧道，
不需要同步仓库；下列远程路径须替换为该机器上的真实路径：

```sh
xbox-gamepad-physics teleop --mode remote --ssh '<ssh-alias>' --remote-python /path/to/venv/bin/python --robotwin-root /path/to/RoboTwin --gpu 0 --resources /path/to/resources --output /path/to/new-session --port 8775 --local-port 8775
# 也可用 user@host 加 --identity /path/to/key --ssh-port <port>。
# 占位符模板：configs/teleop_remote.example.env；显式 --site <file> 才读取。
```

Windows relay 只用于 GPU + WSL + Windows 拓扑：remote 下显式加 `--windows-relay --wsl-interface <interface> --relay-port <port>`。
负责人现有 `bash scripts/teleop_session.sh` 继续读取忽略的站点配置，作为 remote 薄入口；GPU 上需要预装本 wheel，
不再 rsync 整个仓库。它保留 G 的端口身份检查、仅显式 `--stop-existing` 关闭确认的旧会话/隧道、FIFO EOF 清理和超时 watchdog。
该站点适配器的 WSL/Windows 字段继续兼容原配置；可用 `--port`、`--local-port`、`--relay-port` 覆盖测试端口。
local 不调用 G 的远程端口识别或清理。remote 的网关脱离 SSH 会话运行，输出写入远端会话目录的 `gateway.log`；HTTP shutdown、信号和隧道空闲超时共用退出路径。清理会检查本会话进程身份并明确报告失败。Linux/WSL 的正常起停、断开 SSH 后 watchdog 退出，以及主助手沙箱外执行的完整 Windows relay 起停均已通过；K3b 证据见 `build/experiments/release_v030_b3b/ruling1/K3B_RESULT.md`。证据与操作步骤见 `build/experiments/release_v030_b3b/ruling1/REPORT.md`。`--skip-windows-relay` 仅用于 K3a 验证，正常工作流不需要它。

新 live 记录为 **schema 6**：G 的 held 速度/牵引逻辑和 H 的逐指速度驱动保持，网页显示实际关节行程，
overlay 忠实呈现上游信号、阈值不变。schema 3/4 保留即时位置目标，schema 5 保留推进位置目标。
回放在新场景执行记录命令，不把记录的位姿强灌回场景：

```sh
xbox-gamepad-physics teleop-replay ./record.xgpr --resources ./gamepad_resources --robotwin-root /path/to/RoboTwin --output ./replay --steps 300
```

去掉 `--steps` 则回放全部可读记录；JSONL 和二进制 xgpr 均支持。资源和 SAPIEN 版本须与源记录匹配；
记录内的外部资产路径可由 `--robotwin-root` 重定位。`experiments/teleop_replay.py` 和旧 `teleop.*` 检出入口保留兼容包装。

## 运行时固定或释放手柄根部

`load_into_scene(..., fixed_root=...)` 的参数仍决定初始状态。返回的手柄对象提供只读 `root_fixed` 和 `set_root_fixed(fixed: bool)`：只能在前一次 `scene.step()` 完成后、下一次开始前调用，不能与物理步并发。同一棵 articulation 的根关节原地切换，保留根部位姿、关节角/速度及驱动目标，不重新加载资源。

```python
import sapien
from xbox_gamepad_physics.robotwin import load_into_scene

scene = sapien.Scene()  # CPU PhysX；渲染可以使用 GPU
scene.set_timestep(1 / 250)
table = scene.create_actor_builder()
table.add_box_collision(half_size=[0.5, 0.5, 0.025])
table.add_box_visual(half_size=[0.5, 0.5, 0.025])
support = table.build_static(name="support_table")
support.set_pose(sapien.Pose([0, 0, -0.025]))
pad = load_into_scene(scene, sapien.Pose([0, 0, 0.4]), fixed_root=False,
                      collision="sdf")
transition = pad.set_root_fixed(True)
assert pad.root_fixed
signals = pad.gamepad_state()
print(signals.channel("left_x"), transition["signal_delta"])
for _ in range(100):
    scene.step()
pad.set_root_fixed(False)
for _ in range(100):
    scene.step()  # 自由根部恢复重力运动
```

参数必须是 Python `bool`，其他类型报 TypeError。目标状态相同时返回 `None`，不写状态、不唤醒；发生切换时返回字典：`from`/`to` 为 `moving` 或 `fixed`，`pose` 是切换前 `[x,y,z,qw,qx,qy,qz]`（米及四元数），`joint_positions` 和 `drive_targets` 按关节名记录切换前快照，`signal_delta` 是全部标准通道的切换后减切换前差。遥操作 G 直接调用该接口，记录字段和 schema 3–6 的行为保持原样，schema 不升级。

速度语义保持已批准的遥操作实现：**释放时显式清零根部线速度和角速度，再 wake_up；固定时设置 eFIX_BASE，由下一次物理步的求解器使用零根速度，不额外写速度。** 因而固定调用刚返回、尚未 step 时，速度 getter 可能保留旧值，不能将它误解为固定根还会运动。依据是 [SAPIEN 3.0.3 根关节实现](https://github.com/haosulab/SAPIEN/blob/3.0.3/src/physx/articulation_link_component.cpp#L36)：根分支设置 `PxArticulationFlag::eFIX_BASE`；[PhysX 5.3.1 的固定基求解分支](https://github.com/NVIDIA-Omniverse/PhysX/blob/105.1-physx-5.3.1/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L4443) 将根运动速度与加速度设为零。没有为了统一接口而改变既有回放的即时速度字段。

适用范围是 **SAPIEN 3.0.3 的 CPU PhysX**。根类型切换走 eFIX_BASE，不是内部关节的 `setJointType`；[PhysX API 实现](https://github.com/NVIDIA-Omniverse/PhysX/blob/105.1-physx-5.3.1/physx/source/physx/src/NpArticulationReducedCoordinate.cpp#L94) 允许在物理步之外设置 articulation flag。[SAPIEN 构建配置](https://github.com/haosulab/SAPIEN/blob/3.0.3/cmake/physx5.cmake#L5) 指定 PhysX 5.3.1。

本接口的实际切换在 `PhysxGpuSystem` 下明确抛出 `SceneCompatibilityError`，包括 GPU/批量 PhysX。原因是完整的释放/记录契约需要逐对象 CPU 速度和状态访问，而 [PhysX 5.3.1 的根速度写入](https://github.com/NVIDIA-Omniverse/PhysX/blob/105.1-physx-5.3.1/physx/source/physx/src/NpArticulationReducedCoordinate.cpp#L448) 在 Direct GPU API 初始化后非法；[SAPIEN 的 GPU 状态接口](https://github.com/haosulab/SAPIEN/blob/3.0.3/src/physx/articulation.cpp#L239) 也限制逐对象 qvel。不能仅凭 flag getter 改变就声称 GPU 整套语义成立。本接口不提供重建 GPU batch 或缓存重初始化方案。GPU 机器上的 CPU 物理配合 GPU 渲染属于支持路径；多个 CPU 场景也不等同于 GPU 批量物理。重复请求相同状态仍为无操作。

已知问题：手柄倾斜冻结后，摇杆信号会偏约 **0.03**。负责人决定暂不处理；观察和证据见 [倾斜摇杆偏移报告](reports/stick_tilt_deflection_20261013/REPORT.md)。本接口不补偿该偏移。


## 0.4.2 已知边界

SDF 默认的26项冻结按压为23通过，Pair、L3、R3失败，未在本版修复。光栅下 ABXY 可辨；光追的萤火虫噪点和 ABXY 字母变淡仍是已知问题。OIDN降噪不等于字母问题已解决。上述结果不代表硬件标定。

## 2026-11-06：摇杆预压与原生圆锥映射

公共按压弹性力律仍为 `7.4 + 1000*q` N。RoboTwin 为避开 PhysX5.3.1 TGS 的限位外远目标与窄行程止挡耦合，将驱动目标映射为0，并在加载时将−7.4 N预压叠加到具名click DOF的原生qf。CPU上该qf持续到调用方修改，无需每步重施加。依据为 `build/experiments/stick_click_threshold/physx_rootcause/REPORT.md` 和负责人裁定6；这是后端数值映射，不是新的硬件参数。

- The 10.4 N effort cap applies only to the spring drive; the constant preload is outside this cap.
- Preload shares the click DOF external generalized-force channel. A later caller `set_qf` overwrite removes it. Compose external loads with the existing qf rather than replacing it.

距离上限圆锥将父端挂在click child（随按压平移、尚未倾斜），子端挂在最终stick。在同一转心沿中立杆轴取等距L锚点，最大距离 `2*L*sin(23 degrees/2)`。L来自中立collision cap的几何尺度17.914746775954664 mm；它不是硬件杆长测量。原生distance joint禁用最小距离，K=C=0为硬限位类型；保留逐轴23°，不在步后修改位置或速度。离散求解误差仍须以生产参数检测报告为准。

### 裁定8：CPU场景范围（2026-11-07）

RoboTwin 的 `envs/_base_task.py` 使用CPU PhysX场景。**SAPIEN GPU模式暂不支持按压预压。** 此前公开GPU预压函数仅做过模拟buffer测试，未完成native GPU验证，本轮已删除该函数及公开推荐。CPU预压仍在load_into_scene时叠加，无需调用方额外函数。CPU物理配合GPU渲染不受此限制。

SAPIEN3.0.3没有gpu_init后的原生钩子；加载器不替调用方初始化、步进或管理全局生命周期。GPU模式不应静默加载成没有预压的软弹簧；full_controls的GPU加载明确报告暂不支持。

## 2026-11-07：a2 后端候选

候选代码和原始数据位于 `build/experiments/stick_click_threshold/robotwin_candidate/`。新摩擦输入 `joint_friction_params` 按关节名给出 `static_effort`、`dynamic_effort`、`viscous` 三个带证据的 Parameter；转轴单位分别为 N*m、N*m、N*m*s/rad。新模式清零对应关节的旧系数，未配置的关节保持原路径。

显式选择 `joint_friction_viscous_mapping=drive_damping` 时，总原生 drive 阻尼为 D原+b，friction getter 的 viscous 实际为0。它与弹簧共用原 drive force_limit，未饱和区间才对应无界的线性粘性项；不在两个通道重复施加 b。实际小惯量的 native-friction viscous 通道存在已复现的数值响应差异，候选报告保留了对照。

`native_d6_cone` 从公共 motion 读取角度和 pivot，只限两 swing，平移与 twist 为 FREE；默认依赖随引擎 Release 提供的 `sapien==3.1.0.dev0+concon.physx5.11.a6`（a2 至 a5 仍可用于加载）。旧 stock/a1 虽有同名 setter，但未启用 swing motion。历史 distance 资源继续可加载。

候选在手柄 articulation 上显式设置64/16迭代，全局配置和球体属性未修改；PhysX关联求解组的迭代仍可能受组内最大值影响。默认10/1对照的 View/Menu/Guide 退化结果保留。64/16候选按原书面判据通过T1/T2、圆锥和T3，T4保持原23个通过项；Pair/L3/R3仍为历史失败。参数是仿真兼容拟合，未作实物识别，保留工况差异和额外过界驱动压力诊断在报告中单列。


## v0.4.2 默认策略

本版本将已验证的 RoboTwin full_controls 策略纳入默认 reference 和 packaged build_data，正常构建不再需要外传实验 calibration，也不依赖忽略的 build 目录。上方2026-11-07的“候选”节保留为历史过程。当前证据见[版本报告](reports/v0.4.2/robotwin.md)、[公开验证摘要](reports/v0.4.2/robotwin_validation.json)和[版本化参数记录](../references/robotwin_v042_policy.json)。

默认四个倾斜关节 static/dynamic effort=0Nm，b=.0018707873827064705N*m*s/rad，旧 coefficient 清零；0是独立仿真兼容族的选择，不是硬件干摩擦识别。原线性K不变，D总=D原+b，native friction getter 的 viscous 为0。弹簧/粘性共享原力限，饱和区间不等价于无界线性粘性。原 4 ms 的 per-articulation 64/16 来自双引擎同输入 View 数值对照；当前按物理步长选迭代，见下一节。球体属性不改。

默认角锥为native_d6_cone；click.child和stick共pivot，只限两swing，角度读公共23°，平移/twist为FREE。CPU加载继续叠加−7.4N预压，target0弹簧1000N/m，click行程0.4mm。ABXY1.22mm、原信号/死区保持。历史distance和旧mu=.1来源留在版本化记录，历史资源仍可加载。

checkout中已有批准输入时可直接运行：

```sh
python scripts/build_resources.py --inputs . --output ./gamepad_resources --backend robotwin
export XBOX_GAMEPAD_PHYSICS_RESOURCES="$PWD/gamepad_resources"
```

调用方仍通过load_into_scene加载自己创建的CPU场景；场景设置和生命周期由调用方管理。a3制品及最终集成验证由发布流程提供，历史完整物理结果来自a2，不把依赖声明冒充a3实测。


## 按物理步长选择迭代（2026-11-10）

负责人选定方案 (a)：保持力学参数、持续预压和角锥机制，按调用方场景的物理步长选择数值求解策略。`references/full_controls.json` 的 `backend_options.robotwin.solver_iterations.validated_points` 与 packaged build_data 同步；每个点的 `timestep_s`、`position`、`velocity` 都使用带单位和完整证据的 Parameter。这是数值策略，不是机械参数。

| 已验证物理步长 | 位置/速度迭代 | 完整 T1 / T2 / 圆锥 / T3v2 / T4 |
|---|---|---|
| 1 ms | 10/1 | 6/6、12/12、6/6、10/10、25/26（Pair 失败） |
| 4 ms | 64/16 | 6/6、12/12、6/6、10/10、23/26（Pair/L3/R3 失败） |

加载器在加载时读取 `scene.timestep`，选“不小于实际步长的最小已验证步长”：0.5 ms 使用 1 ms 的 10/1，2 ms 使用 4 ms 的 64/16。大于 4 ms 时沿用最大点 64/16，并发出 `RuntimeWarning` 明确提示步长未经验证；继续加载。中间点的选择规则不代表它们已通过完整验收。SAPIEN 用单精度保存步长，1 ms 实际读回约 0.001000000047 s，因此边界相等使用 1e-7 相对容差；该容差只处理数值表示误差。

[SAPIEN 3.0 场景源码](https://sapien-sim.github.io/docs/_modules/sapien/wrapper/scene.html)定义了 `timestep` 属性；`get_timestep()` 返回该属性。本次在指定计算节点的 3.0.3/a3 CPU 环境核对了两者的原生读回和实现。

```python
scene.set_timestep(0.001)  # 必须在加载前设置
pad = load_into_scene(scene, pose, fixed_root=True)
print(pad.solver_policy)
# 加载时的 timestep_s、validated_timestep_s、iterations、source
print(pad.articulation.get_solver_position_iterations())
print(pad.articulation.get_solver_velocity_iterations())

# 调用方明确覆盖；source="override"，不宣称该组合已验证
pad = load_into_scene(scene, pose, fixed_root=True, solver_iterations=(20, 2))
```

`pad.solver_policy` 是不可变的加载时记录。**场景在加载后改变步长时，由调用方负责重新选择/设置迭代；加载器不会逐步监控或自动重配。** 原生迭代随后被调用方修改时，当前值应从 articulation getter 读取。历史固定 `position`/`velocity` 资源仍可加载。

迭代数也会扩散到机器人：[PhysX TGS 源码](https://github.com/NVIDIA-Omniverse/PhysX/blob/5ca9f472105a90d70d957c243cb0ef36fe251a9f/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp#L1671-L1707)按岛聚合，并在合批时取最大迭代。手柄与手接触形成同岛时，或独立岛被合批时，手和机器人可能承担手柄的高迭代成本。1 kHz 下的 10/1 选择降低本次已验证场景的主要开销；不依赖休眠，不切换限位，不改变全局迭代或球体属性。本次始终唤醒的冻结接触基准完整步中位数 389.7 µs、p95 412.6 µs，但 9000 步中 9 步超过 800 µs、最大 1222.5 µs，因此严格逐步 ≤800 µs 的要求未满足。

证据包括[原 4 ms View 对照](reports/v0.4.2/robotwin_validation.json)、[1 ms 完整部署诊断及 64/16 对照](reports/2026-11-10-station-rtf/click_switch.md)与[正式默认路径复跑](reports/2026-11-10-timestep-solver/README.md)。1 ms 与 4 ms 的原通过病例均须逐项保留，不能用总分抵消退化。该证据范围限于仿真验收，不等于任意接触负载或实物标定。

### 正式 CPU 验收入口

在具备批准输入资源和 a3 环境的 checkout 中运行（先把 checkout 与 `src` 加入 `PYTHONPATH`）：

```sh
export DISPLAY='' CUDA_VISIBLE_DEVICES='' PYTHONDONTWRITEBYTECODE=1
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1
export PYTHONPATH="$PWD:$PWD/src"
python3 -m tests.acceptance.robotwin.timestep_suite \
  --timestep .001 --resources "$VALIDATION_RESOURCES" --output build/acceptance-1ms
python3 -m tests.acceptance.robotwin.timestep_suite \
  --timestep .004 --resources "$VALIDATION_RESOURCES" --output build/acceptance-4ms
```

输出目录需为新目录。指定节点运行时用 `taskset -c 8`，只用 CPU、无 renderer。入口通过公共资源解析和默认加载器运行，不传求解器 override；每个病例归档实际步长、选中策略和原生迭代读回，`summary.json` 列出完整通过集合、T4 原通过项退化及 `accepted`，不满足预期时返回非零退出码。

4 ms 冻结协议 JSON 保持原样；1 ms 在内存中按相同物理时长换算：圆锥共 2000 步、加载 1000 步；T3v2 各阶段 1000/500/1000/500/500；T4 稳态窗口 500 样本，阻塞窗口 100 个间隔，40 s 预算 40000 步，返中计时使用实际协议步长。T1/T2 原有秒时钟同步取 1 ms。球体半径仍 4 mm、质量 50 g，力学参数和评分阈值不变。换算表见 `tests/acceptance/robotwin/timestep_protocol.py`。

## 场景选项：每迭代施加外力（SAPIEN a4，2026-11-29）

负责人 2026-11-22 采用的生产配置：SAPIEN 场景选项 `enable_external_forces_every_iteration=True`；迭代数策略不变（1 ms 10/1，4 ms 64/16），不提高迭代数，CFM 保持默认。

**原因。** PhysX TGS 默认把外力和关节力（`set_qf`、`add_force` 等）在每一步开头作为一次冲量施加，不分摊到各个位置迭代，弹簧力平衡因此偏离。弹片按键研究中，在项目迭代策略下静平衡误差最高达行程的 76.7%；A 键在 1 ms 下从 12.8% 行程降到开启后的 6e-6 %。开启该选项后，协议 v3 的单点力 184/184、关节体指尖 32/32 全部通过；整手柄冻结套件 1 ms 与 4 ms 都是 59/60，没有新失败，唯一失败是历史已知的 Pair。证据见[弹片原型报告](reports/2026-11-19-snap-prototype/README.md)的"根因与阶梯表"RC1、"协议 v3"和"负责人对 v3 的决定"。

**要求。**
- 需要 SAPIEN `3.0.3+concon.physx5.6.1.a4`。a4 等于 a3 加上这个场景选项的绑定和读回：默认值为 False，与上游一致；PhysX 补丁与 a3 逐字节相同；不包含 CFM 绑定。构建配方见 `experiments/robotwin/sapien_a4/README.md`。a4 已作为[引擎 Release](https://github.com/5o1/xbox_gamepad_physics/releases/tag/sapien-3.0.3-concon.physx5.6.1.a4)发布；`robotwin` extra 当时安装包含该选项的 a5（[5o1/SAPIEN fork 的引擎 Release](https://github.com/5o1/SAPIEN/releases/tag/3.0.3-concon.physx5.6.1.a5)）。
- PhysX 只在创建场景时读取这个选项，场景创建后不能再改。它要求 TGS：`enable_tgs=False` 时同时打开该选项，会在创建 PhysX 系统之前抛出 `ValueError`。
- 由创建场景的一方打开（RoboTwin fork、采集台各自在场景配置中打开，属于其他仓库）。本包的 `robotwin.create_scene` 也是创建场景的一方：在 a4、a5 或 a6 且全局配置为 TGS 时，只在这一次创建期间打开该选项，创建后（包括出错时）恢复原来的全局 PhysX 场景配置；其他版本和 PGS 配置不变。`load_into_scene` 不修改全局配置和场景。

```python
import sapien
from xbox_gamepad_physics.robotwin import load_into_scene, recommended_scene_config

config = recommended_scene_config(0.001)   # 只返回值，不应用
# {'enable_tgs': True, 'enable_external_forces_every_iteration': True,
#  'timestep_s': 0.001, 'solver_iterations': (10, 1), 'solver_policy_source': 'timestep_policy'}
sapien.physx.set_scene_config(              # 全局设置，影响之后创建的所有场景
    enable_tgs=config["enable_tgs"],
    enable_external_forces_every_iteration=config["enable_external_forces_every_iteration"],
)
scene = sapien.Scene()                      # 选项在这里固定
scene.set_timestep(config["timestep_s"])
pad = load_into_scene(scene, pose, fixed_root=True)
print(pad.scene_flags)
# SceneFlags(enable_external_forces_every_iteration=True, source='physx_scene_readback',
#            sapien_version='3.0.3+concon.physx5.6.1.a5')
```

`recommended_scene_config(timestep_s)` 中的 `solver_iterations` 只是说明：它是加载器按资源中的步长策略为这个步长选择的迭代数，加载时自动应用到手柄上。

**加载器的行为。** `load_into_scene` 在加载前从 `scene.physx_system` 读回一次这个选项，结果存入只读的 `pad.scene_flags`：
- 读回为 True：不提示。
- 读回为 False：发出 `SceneFlagWarning`（`RuntimeWarning` 的子类），写明后果和打开方法。
- 安装的 SAPIEN 没有读回接口（a3 或上游 3.0.3）：同样发出 `SceneFlagWarning`，说明无法确认；`scene_flags.enable_external_forces_every_iteration` 为 None，`source="unavailable"`。

三种情况都继续加载，不修改场景。调用方可以按类别过滤这条警告。手柄的原生圆锥版本检查接受 a2 至 a6。

**其他后端。**
- Isaac Lab：设置 `PhysxCfg.enable_external_forces_every_iteration=True`。Isaac Lab 2.3.2 中它默认为 False，3.0 起默认为 True。本包的 Isaac preview 目前不检查这个设置。
- MuJoCo：不适用。MuJoCo 的按键限位问题是另一个根因（RC3），见弹片原型报告。

**已知风险和未验证范围。** [PhysX #607](https://github.com/NVIDIA-Omniverse/PhysX/issues/607)报告，开启该选项并施加关节力时，入射关节力读数可能出错；本包不使用这个读数。a4 只在 CPU PhysX 上验证过（默认值、读回、PGS 拒绝、RC1 单自由度平衡）；GPU PhysX 下的行为未验证。

## 弹片按键继电器（SAPIEN a5，2026-11-29）

负责人 2026-11-29 决定（D2 = d，原话："d，但是为什么要等上游？"）：翻转逻辑留在本包的 Python 里，由 `load_into_scene` 注册；SAPIEN a5 只提供通用、默认无作用的步前回调。曲线参数是按机构分组推导的建模选择，不是 1708 实测，见[弹片按键参数](reports/2026-11-19-snap-prototype/SNAP_PARAMETERS.md)和 `references/full_controls.json` 的 `snap_switch_model`。

**范围。**
- 12 个关节使用翻转模型：硅胶圆顶 A/B/X/Y/View/Menu/Xbox，轻触开关 LB/RB/Pair，十字键两个摇板（双向，两侧镜像）。
- L3/R3 保持线性预压模型（负责人原话："保持线性模型"）。
- MuJoCo 后端和 Isaac preview 没有翻转模型。

**模型。** 每个键有两条线性驱动分支：未按下分支 H（行程 0 处为预压 f_preload·Fp，u_peak 处为峰值 Fp）；按下分支 L（u_valley 处为 f_valley·Fp，u_release 处为 f_release·Fp）。四状态继电器在每步开头按关节位置切换分支：
- released → pressing：q ≥ q_peak，切到 L；pressing 中回到 q < q_peak 是中止的按压，回到 H。
- pressing → pressed：q ≥ q_release（上膛），分支不变。
- pressed → releasing：q ≤ q_release。
- releasing → released：q < q_a（u_a 为卸载回到 H 分支处）；releasing 中再按到 q ≥ q_valley 回到 pressed。

**松开阶梯（负责人 2026-11-30：“修”）。** releasing 期间，q_release 以上用 L 分支（参考卸载路径），[u_a, u_release] 内用若干平台驱动逼近连续参考曲线的卸载段（从 f_release 平滑升到 u_a 处的 f_H(u_a)）。力区间在 r_on 处分成两段，r_on 恰为平台边界；每段等分为不超过 0.1 Fp 的子区间，平台力取子区间中点。硅胶圆顶与轻触开关 6 个平台、最大台阶 0.086 Fp，十字键 4 个平台、最大台阶 0.091 Fp。PhysX 关节驱动刚度必须非负（下降段需要负刚度，且负刚度在 |k|·dt² 超过关节质量时不稳定），所以平台是刚度为 H 分支 0.001 倍、目标点很远的近似恒力驱动。参数记录在 `snap_switch_model.release_unload_steps`，推导见[弹片按键参数](reports/2026-11-19-snap-prototype/SNAP_PARAMETERS.md)。

只在驱动改变时写驱动：按下一次 1 次，松开一次为平台数加 1 次（6 或 7 次）。弹片键的驱动力上限取 max(生产值, 1.05 × max(f_H(u_release), f_L(1)) × Fp)，保证两条分支在全行程内不被截断。

**运行方式。**
- SAPIEN a5 和 a6，CPU PhysX：每个手柄注册一个 C++ 区间门（`PhysxSystem.register_pre_step_band_callback`）。C++ 每步读一次关节位置，与当前区间比较；只有某个键离开区间时才调用 Python，由 Python 换状态、写驱动、更新区间。无需调用方做任何事。
- a3、a4 和上游 SAPIEN：没有步前回调，翻转模型默认关闭：弹片按键保持生产线性驱动（与加入继电器之前逐位相同），`pad.snap_modes()` 报告 `"production"`，加载时发出 `SnapUpdateWarning`（`RuntimeWarning` 的子类）。要在这些版本上使用翻转模型，调用 `pad.enable_snap(manual=True)`；此后必须在每次 `scene.step()` 之前调用 `xbox_gamepad_physics.robotwin.update_snap(scene)`，否则按键停在最后的翻转分支上。
- GPU PhysX：不支持，翻转模型关闭，按键保持生产线性驱动，发出 `SnapUpdateWarning`；不能开启。加载继续。

a5 的构建配方、接口和验证见 `experiments/robotwin/sapien_a5/README.md`。a5 发布在 5o1/SAPIEN fork（分支 `concon/3.0.3-physx5.6.1`，[Release 3.0.3-concon.physx5.6.1.a5](https://github.com/5o1/SAPIEN/releases/tag/3.0.3-concon.physx5.6.1.a5)）。

**脚本模式。**
- `set_joint_target(name, target)`（`set_gamepad_targets` 也经过它）把该弹片键切到脚本模式：恢复生产线性驱动，继电器不再改它。脚本按压不检验翻转模型。
- `restore_passive_targets()` 让所有弹片键回到翻转模型，并按当前位置重新同步状态。
- 直接写位置（`set_gamepad_state`、`set_joint_positions`）不改模式；下一步开头继电器按新位置更新。
- `pad.snap_modes()` 读回每个键的模式（"snap" 或 "scripted"），`pad.snap_states()` 读回状态（"released"、"pressing"、"pressed" 或 "releasing"）。

**开销。** 安静节点（负载约 1）上，CPU 1 ms、没有切换的步，每个手柄的额外开销中位数为 0.40 / 0.34 / 0.27 µs（1 / 2 / 8 个手柄），p99 不超过 0.76 µs；负责人预算是每手柄 2 µs。发生切换的步，单手柄约多 27 µs。负载 9–10 的节点上，2 个手柄的 p99 为 2.16 µs，各段之间的 p99 差值在 −0.36 到 3.8 µs 之间波动，以噪声为主。采集台实时率基准需要采集台的包，本轮没有运行。

**验证（2026-11-29，a5，CPU）。**
- 协议 v4（`experiments/common/snap_prototype/protocol_v4.json`，运行前登记）：单点力 184/184、关节体球形指尖 32/32，1 ms 与 4 ms 全部通过。加入松开阶梯后的协议 v4.1（`protocol_v4_1.json`，2026-11-30 运行前登记）同样 184/184、32/32 通过，切换次数与预期相同。每个用例的分支切换和触点翻转次数都等于用例预期（最多 2 次），4 ms 没有抖动。复现门：不启用 v4 曲线时，两个 v3 指尖用例逐项复现。
- 整手柄：A、LB、RB 和十字键上的准静态关节力 0 → 2 Fp → 0。按压发生在 0.999–1.003 Fp，松开发生在 0.343–0.347 Fp，触点各翻转 2 次。回归测试：`tests/acceptance/robotwin/test_snap_relay_pad.py`（A 与十字键上）。
- 冻结套件 T1/T2/圆锥/T3v2/T4：1 ms 与 4 ms 的通过集合与 a4 基线相同（1 ms：圆锥 5/6、T4 25/26，Pair 失败；4 ms：T4 23/26，Pair、L3、R3 失败），没有退化。不加继电器时，a5 与 a4 的结果逐项相同。加继电器后，T4 在 98% 行程处记录的球的指令力：面键从约 1.07 N 降到约 0.15 N，十字键从约 1.23 N 降到约 0.89 N，LB/RB 只增加约 2%。这是算术结果：沿按压方向的推力等于键在该行程的回复力（线性 1.57 N ×（u + 0.015），弹片 f_L(u) × Fp），记录值还含 0.49 N 竖直重力补偿；逐控件核对见[弹片按键参数](reports/2026-11-19-snap-prototype/SNAP_PARAMETERS.md#整手柄-t4-末端力的变化2026-11-29a5cpu)。

**已知局限。**
- "只在翻转时穿过 `r_on`" 只对力驱动成立。位置控制的压头（伺服）可以把键停在任意位置，包括 `r_on` 附近。
- 位置控制的压头松开时，回弹力按平台台阶上升，每步跃变最大 0.085–0.091 Fp（协议 v4.1 球形压头，1 ms 与 4 ms；修复前为 0.88–1.11 Fp）。4 ms 下快速点按时一步可能跨过两个平台（Guide 点按 0.171 Fp）。
- 每个平台有很小的正刚度，因此在很窄的力窗口内（刚度 × 平台宽度，不超过 3.4e-4 Fp）是稳定静止点；只有松开后载荷再次升高才可能停在平台上，且 r_on 是平台边界，没有平台跨过它。慢速力扫描（1.2 Fp 到 0，1 ms 与 4 ms）在 (u_a, u_release) 内没有静止点。
- 未改变：按下时（位置控制）在 u_peak 处从 H 切到 L，回弹力一步下降约 0.80–0.88 Fp；在 u_peak 与 u_release 之间中止按压时，从 L 切回 H，回弹力一步上升约 0.73–0.87 Fp。这两处是翻转本身，改动会减慢翻转、影响 K2。
- 只在 CPU PhysX 上验证；没有做 RL 或实物标定。
