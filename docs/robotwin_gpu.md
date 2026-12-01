# RoboTwin 的 SAPIEN GPU 物理

本文记录经 P1 第一阶段评审批准的设计及后续验证方案。
当前环境是 SAPIEN `3.1.0.dev0+concon.physx5.11.a6`、Python 3.11/3.12 和外部 CUDA PyTorch。
生产配置使用 `full_controls`、SDF、TGS、每迭代外力选项和原生 D6 角锥。
手柄的迭代策略沿用资源中的 1 ms → 10/1、4 ms → 64/16。手柄没有 mimic 关节。

GPU 加载、批量 handle、预载监测、原生渲染绑定和批量 snap 继电器已实现。
负责人接受 a5 的继电器平价证据，并将 CPU/GPU 接触差异列为单独的验证目标。

## 原生 mimic 的 GPU 创建顺序

在 a6 开启 `enable_external_forces_every_iteration` 时，通过 articulation builder 在插入场景之前
创建 native mimic。两独立 slider articulation 的 1 ms 测试中，四参数接口和显式轴接口均完成
初始化及 300 步，约束 `q_b = 0.5 q_a + 0.02 m` 的残差均为 −1.91×10⁻⁸ m。
同参数在插入场景后调用四参数接口时，PhysX 拒绝创建，虽然 GPU 初始化仍成功，残差约 −0.0648 m。
显式轴接口会移除再插入 articulation，外力选项开启时该测试在 `gpu_init()` 报 CUDA 716，
关闭时完成 300 步且残差为 −1.91×10⁻⁸ m。将初始关节坐标设置在约束关系上可避免非零偏移的
初始修正冲量。本实验的生产手柄没有 native mimic 关节。

依据为 a6 fork 的 `python/py_package/wrapper/articulation_builder.py`、`src/physx/articulation.cpp`
和 [NVIDIA PhysX 5.13 的 GPU articulation ID 修正](https://github.com/NVIDIA-Omniverse/PhysX/blob/ovphysx-0.8.0/physx/CHANGELOG.md#L93)。

## 加载、调用与重初始化

1. 调用方调用 `sapien.physx.enable_gpu()`，创建一个 `PhysxGpuSystem`，
   并将它传给各 `sapien.Scene`。在插入任何刚体之前为子场景设置
   `set_scene_offset(scene, offset)`，并在批次存续期间保留各 scene 的引用。生产场景参数可从
   `recommended_scene_config(dt)` 获取。选定与 SAPIEN 配合使用的 CUDA stream，按
   `gpu_set_cuda_stream` 的约定交接来自其他 Torch stream 的数据。
2. 每个子场景调用现有入口 `load_into_scene(scene, pose, fixed_root, ...)`。GPU 返回
   一个待绑定的单手柄 handle，保留 `articulation` 和加载元数据。构造时用
   `get_active_joints()`、关节 DOF 和 articulation DOF 验证具名绑定。用 URDF builder 的
   initial pose 传入 **子场景局部位姿**，让 SAPIEN 在插入时施加 offset。
   装配 drive、行程限位、初始弹片分支和 D6 轴框架应在第一次仿真之前完成。
   旧距离约束在 direct GPU 下会被 PhysX 拒绝，遇到要求该约束的资源时应明确报错。
3. 调用方在所有对象插入后调用 `system.gpu_init()`，也可经由 `scene.physx_system.gpu_init()`。
   GPU 路径首次注册时在类上安装一层 wrapper。它保留安装时可调用的前驱、原样传递调用和返回值，
   并仅在前驱成功返回后运行本系统的 post-init。进程级索引使用系统的弱引用；
   每系统一个普通步前回调关联该系统的记录，回调与记录避免反向持有系统或 scene。
   调用方保留的 GPU handle 持有相应的 scene 和系统包装对象。每次 init 通过实际注册的 root
   和场景所有权核对仍存续的记录。初始化或 post-init 抛错时，当前代不可用，并传播原错误。
   调用应通过安装后查找的方法进行，提前缓存的 bound method 会绕过 wrapper。
4. 每次成功初始化都重新枚举系统当前的 articulation root，按引擎分配顺序构造
   root → CUDA row 映射，检查所有绑定，并获取新的 CUDA 视图和形状。
   `articulation.gpu_index` 是原生 PhysX ID，CUDA row 由系统 root 枚举决定。
   用 root 和子场景关联注册记录，增删对象时在重初始化中清理失效绑定。
   重建该代的 qf 并应用一次，重新采样或恢复弹片与脚本 target 后，才将该代标为可供批次使用。
5. 调用方以 `bind_gpu_batch(pads)` 按传入顺序绑定同系统、同 profile 和关节布局的手柄。
   例如 `pads[7]` 对应 env id 7，与打包后的 CUDA row 无关。系统可同时包含任务本身的
   articulation 和其他 profile 的手柄。多个批量视图共享系统中的预载与继电器记录。
   通过系统或任一子场景每个物理 tick 只步进一次。读取、命令、reset 和力写入都在完整步之间
   串行执行。使用 `step_start()/step_finish()` 时，两者之间无状态读写。
6. 添加或删除任一 PhysX 对象后，调用方先重初始化系统。handle 保持同一 env id 顺序，
   使用新一代映射，选择到已移除的手柄则报错。旧代缓冲区、索引、接触查询均随该代失效。
   成功重初始化后，存续手柄继续原有的脚本或 snap 模式。新手柄从当前 q 同步到初始 snap 状态，
   存续的 snap 手柄保留继电器历史并由下一次步前采样评估跨界。

G-1 B1 实测类级 wrapper 的两种调用入口、链式调用以及实例赋值失败。B2 实测单次
`gpu_apply_articulation_qf()` 跨步保持，重初始化后存续的 articulation 可保留原生力，
而新 staging qf 已清零。a5 原始实现见 5o1/SAPIEN 标签
`3.0.3-concon.physx5.6.1.a5` 中 `src/physx/physx_system.cpp` 的
`gpuInit`、`allocateCudaBuffers`、`stepStart`，以及该树的
`python/py_package/wrapper/articulation_builder.py` 和 `python/pybind/physx.cpp`。

### 初始化期间的暖启动步

`gpu_init()` 在分配缓冲区前执行一次实际仿真步。这一步绕过普通步前回调，公开的
`step_count` 仍为 0，新手柄尚未施加 L3/R3 的广义预载。保留实际暖启动状态作为首个观测。
以下是 a5 的历史数据。G-1 B3 的构造绕过探针给出首批数据。第二阶段使用公开加载入口、
生产 SDF 和每迭代外力选项复测固定根行，得到了相同的首步数值：

| 步长 | 暖启动后 L3 / R3 位移 (µm) | 暖启动后 L3 / R3 速度 (mm/s) | 施加预载并执行首个显式步后 L3 / R3 位移 (µm) |
|---|---|---|---|
| 1 ms | 4.249297 / 4.161971 | 7.001990 / 6.799233 | 0 / 0 |
| 4 ms | 32.740776 / 30.656458 | 8.668151 / 7.718939 | 0 / 0 |

第二阶段记录暖启动后、显式第 1、3、8 步的 L3/R3 q 和 qd，以及新旧手柄重初始化的根位姿。
测试多个三轴非零偏移、选择固定根写局部位姿与 GPU 根模式切换。绕过合成器清除一行原生 qf 后，
第 8 步 L3/R3 位移在 1 ms 为 51.099 / 46.123 µm，在 4 ms 为 47.789 / 43.678 µm；
配对的预载固定根行在第 8 步保持零位。25 µm 的诊断阈值落在这两组数据之间。
在 a6 上，L3 暖启动位移在 1 和 4 ms 分别为 4.249 与 32.741 µm。预载固定根行的
L3 第 8 步位移为 −5.625 与 −5.681 µm，清除 qf 的对照为 51.099 与 47.789 µm。
两个步长的故意绕过试验均触发诊断。

### 广义力合成

`gpu_force_composer(system).apply_qf(efforts)` 接收 `{articulation: qf_tensor}`。
每个 CUDA float32 向量以该 articulation 的活动 DOF 顺序表示**调用方的外加广义力**
（移动轴为 N，转轴为 N·m），可同时提交手柄、机器人和其他 articulation 的多行。
同一 articulation 有多个外力来源时，调用方先合并。提交的向量替换该对象的前次外加量，
省略仍存续的行表示保留，提交零向量表示清除。合成器可以在第一次 init 之前登记外力，
由 post-init 统一提交。合成器在应用前检查系统归属、DOF 长度、设备、dtype、有限性，
并持有独立副本。伪代码中的 `external_qf` 只包含调用方外加项：

```python
pads = [load_into_scene(scene, pose, fixed_root=True) for scene in scenes]
system.gpu_init()
gamepads = bind_gpu_batch(pads)
forces = gpu_force_composer(system)

forces.apply_qf({robot: robot_qf, pads[0].articulation: external_qf})
system.step()
sample = gamepads.gamepad_state()
```

合成器从已登记的外加量和资源中的常量预载重建系统**整张** qf，缺省项及 padding 为零。
L3/R3 的弹簧位置 target 保持 0，常量预载为每个关节 −7.4 N，独立于弹簧的原生力限。
2026-11-06 的 `stick_click_threshold/physx_rootcause/REPORT.md` 记录了用偏移 target
替代这一预载的失败。正常步进与 reset 不需要重施整张 qf。
**直接写入 `cuda_articulation_qf` 再调用 apply 会覆盖整张原生 qf，可能清除手柄预载。**
调用方应通过同一系统的合成器发布。a6 没有 qf fetch，诊断中的预载、外加量及总量均标作
**已提交命令**。`set_preload_check_idle(env_ids, idle=True)` 供调用方标记确知没有接触按压的
环境，观察已完成的显式步。连续两个样本超过 25 µm、且合成器没有记录外加 click 力时，
诊断标记可疑并发出一次警告。监测避开 init 和 reset 后的首个显式步边界。
阈值由有预载和无预载的生产回程对照确定。这是位移证据，物理状态与控制命令保持原值。

## 批量 handle 与 reset

拟定类 `RoboTwinGpuBatchedGamepadHandle` 实现
[`BatchedGamepadHandle`](../src/xbox_gamepad_physics/backends/common/handle.py)。
接口沿用 [Isaac 批次](../src/xbox_gamepad_physics/isaac/batch.py) 的命名与选择顺序。

| 接口 | 约定 |
|---|---|
| `joint_positions`、`joint_velocities` | 返回所选 env 的 K×J CUDA float32 张量，列按 `joint_names` 排列。全选时 K=N。每次系统取样集中 fetch，再按映射 gather。默认给独立快照，`copy=False` 省略附加副本，结果仍只用于读。 |
| `gamepad_state(env_ids, task_mask=...)` | 用 `signals_torch.TorchSignalMapper` 的 CUDA float64 决策模式返回 `SignalBatch`，包含规范 32 通道、可用/任务/动作 mask、设备 ID 与带名字的物理事件。批次结果与标量 `GamepadState` 使用相同的运动契约，重点验证数字接点、十字键投影和未提供通道。 |
| `set_joint_positions`、`set_gamepad_state` | 支持 K×J 全量或 `NamedJointBatch` 的具名稀疏列。按所选 env 写 q，保留 qd 和驱动 target。q 跳变后的探针与立即读取的 link 位姿需要更新 kinematics。 |
| `set_joint_targets`、`set_gamepad_targets`、`restore_passive_targets` | 先验证整次命令，再只接管所选 env 和列中的 snap 关节，写 CUDA position targets。恢复时普通关节还原资源 target，脚本接管过的 snap 关节从当前 q 恢复。位置 target 操作保留 velocity target；内部 snap target 可为模型要求的行程外值。 |
| `root_poses`、`root_twists`、`root_fixed` | 从 root link data 取得局部位姿 `[x,y,z,qw,qx,qy,qz]` 和 `[vx,vy,vz,wx,wy,wz]`，从原生 root joint type 读取各 env 的模式。根数据接口在 fetch/apply 时完成 offset 转换。 |
| `set_root_fixed(fixed, env_ids=...)` | 在完整步之间对选中且模式要变化的 root 使用原生 `eFIX_BASE` 绑定并读回。锁定保留位姿、q/qd 和 target，首步测量零基座速度。释放时先设置 free，再按 GPU root data 路径显式清零根速度，最后 wake。标量视图给出与 CPU 形状一致的切换记录，数据取自 CUDA。 |
| `reset(request, env_ids=...)` | 批量 reset 将选中行的 q 回到构造位置、qd 回到零，再覆盖请求提供的列。缺省根位姿和速度保留。支持 `passive` 和保留 target/脚本模式的 `retain`（也接受 RoboTwin 拼写 `preserve`）。`passive` 使选中 snap 行按最终 q 重新同步。 |
| `select(env_id)` | 返回实现公共标量协议的视图，复用同一套 CUDA 读写，信号以 `GamepadState` 输出。标量显式 `ResetRequest` 保持 RoboTwin 部分更新语义，即省略的关节字段保留。 |

reset 先检查 env id 的范围、唯一性与顺序（整数序列或同设备一维 int64 张量），再检查
命名列、形状、设备、dtype、有限值、所提交 q 的行程和现有 D6 角锥约束、根姿态的单位四元数，
以及固定根与非零根速度的冲突。固定根位姿写入是待实测能力。先生成完整的写入计划，再在空闲边界
依次提交 root data、qpos、qvel、kinematics 和所需的 target，唤醒需要处理的 root。
稀疏写入之前先 fetch 对应的系统缓冲区，保留未选中行和别的 articulation。逐项验证失败用例
保持 q、qd、root、targets、snap 和合成 qf；另验证驱动已写、CUDA 提交失败时错状态可见且
不会在下一步继续使用半完成的命令。多次 native apply 各自提交，运行时错误后需要重初始化，
其恢复能力通过负载故障测试确认。

GPU `diagnose_scene` 和批次诊断按实际 owner scene 汇总。分别标注生产配置与 live readback、
实际步长/迭代/外力选项、固定状态、局部 root、q/qd、CUDA targets、按关节的 snap 模式及状态、
init 代数、env id 和 CUDA row。qf 显示提交记录，incoming joint force 若查询则以独立量呈现。
诊断的采样发生在完成步骤之后。

## GPU 物理渲染与相机

GPU 加载的每个视觉 shape 保留原来的 link-local 变换，在初始化后用其物理 link 的
`gpu_pose_index` 注册。调用方创建所需 scene 的 `RenderSystem` 和相机，并可通过
`bind_gpu_render(pads, cameras=cameras)` 建立统一的渲染绑定。绑定每帧 fetch GPU body/link
数据，通过 `RenderSystemGroup.set_cuda_poses` 和 `update_render()` 写入渲染变换；
相机组按调用方相机顺序输出 CUDA 图像。物理和 Vulkan 渲染使用同一 GPU，
更新过程采用与物理缓冲区一致的 CUDA stream。重初始化后刷新 shape 索引与渲染组的缓冲区绑定。

a6 源码见 `python/pybind/sapien_renderer.cpp:585–600,810,1053`，
`src/sapien_renderer/batched_render_system.cpp` 的 `init`、`update`、`createCameraBatch`，
以及 `src/sapien_renderer/batched_render_system.cu`。其 kernel 将父 link 位姿与 shape 局部姿态相乘；
`src/physx/physx_system.cpp` 的 GPU fetch 路径提供子场景局部位姿。
第四阶段以 N=4 验证，渲染四组各不相同的键、摇杆和扳机状态，逐图与同姿态的 CPU 物理渲染比较。
分别保存配对比较和错配对照的图像差异，核对每个环境使用自己的物理状态。

相机组的 CUDA 图像只支持光栅渲染器。a6 对光追相机请求 CUDA 缓冲区会抛出
`only rasterization renderer supports camera cuda buffer.`（`src/sapien_renderer/camera_component.cpp:514`），
因此 GPU 物理的批量相机使用光栅着色器；光追只能用于逐相机的普通拍摄路径。
ABXY 内嵌字母的光栅包可用于相机组，见 `docs/robotwin_cap_letters.md`。

## GPU 弹片继电器

采用**原生隐式驱动与稀疏 host 系数写入**。复用
[`snap.py`](../src/xbox_gamepad_physics/robotwin/snap.py) 的 `snap_laws`、`advance`
和 `drive_of`，使用相同的 H/L 分支、force mode、K、D、target 和力矩/力限。
G-1 证实普通 GPU 步前回调可用，CPU band 回调拒绝 GPU。a5 的
`src/physx/articulation_link_component.cpp` 中 `setDriveProperties` 转发 PhysX
`setDriveParams`，G-1 在已初始化的空闲 GPU 滑块上用位移响应实测了刚度修改进入求解器。
相同测试显示 native target 写只改变 host 读回，因此位置 target 统一用
`cuda_articulation_target_qpos` 和 `gpu_apply_articulation_target_position()`。
a6 的绑定没有 drive 系数的批量 CUDA 写入口。生产关节各分支的执行通过脚本与无接触载荷对照验证。

每个 GPU 步开始前执行一次系统级回调：

1. fetch 一次 qpos，批量 gather 所有 snap 列，在 CUDA 上用与 CPU band gate 相同的
   float32 上下边界生成越界掩码。只将候选索引和 q 值传回 host，使用 CPU 的 `advance`
   计算状态和方向。CUDA 带区与 CPU 带区逐条件对照，标量状态规则继续使用原来的精度。
2. `released` 在 q 到达 q_p 时切换到 `pressing`；到 q_r 武装成 `pressed`。
   未武装而退回 q_p 以下回到 H。一次跨越两界时立即武装。`pressed` 在 q ≤ q_r 时进入
   `releasing`，q < q_a 回到 H，q ≥ q_v 回到 `pressed`。
   release 中回到 q_r 以上但低于 q_v 时使用 L。十字摇杆保留已锁定的正负方向。
3. release 内部记录平台编号，复用 [冻结模型数据](../src/xbox_gamepad_physics/build_data/references/full_controls.json)
   的 `max_level_step=0.1 Fp`、`plateau_stiffness_fraction=0.001`，
   以及 `r_on=(u_p+u_v)/2` 处的接点平台边界。在相同 q 序列下选择与 CPU 相同的平台。
   记录快速动作跨多个平台造成的单步累计跃变。
4. 比较实际需要写入的 drive tuple，只对系数改变的关节执行 host
   `set_drive_properties`。有 position target 变化时，fetch 并保留其他行列，
   一次 scatter、一次系统级 apply。仅状态变化可只更新带区。经过 stream 同步边界后推进求解器。
5. 调用方显式接管某关节时，该关节切到资源定义的脚本驱动并退出带区检查。
   `restore_passive_targets` 从当前 q 使用 CPU 的重同步规则恢复分支和方向。
   其余 env、普通关节及 preload 继续原命令。

设 N 为手柄数，S 为每手柄的 snap 列数，E 为当步越界数，C 为其中系数需要改变的数量。
每步 CUDA 带区判断是 O(N×S)，有一次 qpos fetch 和一次候选回传同步。
host 执行 O(E) 状态转换及 O(C) 原生写入。target 更新由一次全系统 fetch/apply 完成，
其工作量取决于共享系统所有 articulation 和最大 DOF。稳态没有 host drive 写。
在 N=1、64、1024 时分别记录稳态、错峰切换、同步切换的回调和整步 wall time
（中位数和 P95）、实际切换数、原生 setter 次数和 target apply 次数，使用相同场景的
步进基线分离继电器开销。GPU 时间测量配合 CUDA events，host 时间包含实际同步等待。

### 继电器平价与接触特征

- 脚本 q trajectory 使用 CPU 接收的同一组 float32 数值，包括阈值最邻近的可表示值、
  一步跨双阈值、未武装回退、释放中重按、平台反向切换、十字键双向、接管/恢复和稀疏 reset。
  对公共状态、内部平台、方向、switch step、选中的 K/D/cap/targets 要求完全一致。
- 相同无接触关节载荷应得到相同有序状态和切换步。a6 的 1 和 4 ms 脚本轨迹与无接触载荷
  测试满足这两组条件。
- 真实球形探针在 1 和 4 ms 复用 A、LB、D-pad up 的冻结 v1 目标轨迹，测量 CPU/GPU
  的 q、qd、接触力、平台、状态及跨界时间。两端比较沿按压轴投影的法向冲量除以 dt。
  负责人将力和事件差异列为接触特征。验收时使用冻结套件自身的阈值判断每个用例。
- 准静态力—位移曲线按同一分支和 q 的重叠区比较，开启与卸载跳变的两侧分别比较。
  预定绝对偏差上限为等效峰值力的 2%（十字键由原始峰值力矩按实际施力臂转换）。
  预算依据为已有 a5 CPU 生产手柄在 0.001 平台刚度倍数下的最大平衡响应偏差 1.44%，
  再加 4 ms 时 1.2 Fp/s 载荷扫描的 0.48% Fp 单步增量，合计约 1.92% Fp。
  将平衡响应的比例用于峰值力预算是近似换算。2% 保留为接触对照的比较尺度，
  小于已登记的 0.1 Fp 平台步长；
  其依据可见 [弹片记录](reports/2026-11-19-snap-prototype/SNAP_PARAMETERS.md)。
  快速跨级另行逐步报告。脚本切换步仍要求完全一致，冻结套件阈值照旧执行。
- a6 的六组球形探针中，CPU/GPU 的有序状态均一致，接触力轨迹仍存在差异。每步力差峰值
  例如 1 ms LB 为 1.795 N、4 ms D-pad up 为 0.0892 N。单因素对照让被按关节在两端都使用
  脚本线性驱动，差异仍可测量。a5 历史上的 4 ms LB 额外释放—再按下在 a6 的同场景复测中未出现。
  a6 Direct GPU 初始化日志还显示引擎自动禁用休眠。接触阶段各机制的具体贡献尚待进一步隔离。

## GPU 冻结验收执行器

在 `tests/acceptance/robotwin/` 增加独立 GPU 执行器。用公开 GPU loader 建场景并验证单系统
批量调用顺序。复用冻结协议、`timestep_protocol.resample_suite`、T4 的
`PressTrajectory`/`PressStop` 和评分定义、现有探针的几何及力律。T4 v1 保持显式 PD 球力，
v2 保持三轴原生隐式 probe drive 和同一个 press-stop 力估计，逐步 position target 走 CUDA buffer。
T1/T2、cone、T3v2 的施力点与方向由器具局部尺寸和实时 link pose 推导。
每子场景独立记录用例轨迹、状态与结果，共享系统每 tick 推进一步。

| 套件 | 每个步长与运行模式的冻结用例数 | 观测与施力 |
|---|---:|---|
| T1 | 6 | 两侧及倾角夹具、轴向扫力、click 行程和阈值 |
| T2 | 12 | 各倍数恒力、稳定窗的最值 |
| cone | 6 | 世界点力及力矩、实时 shaft 角锥与回中 |
| T3v2 | 10 | 已登记 cap 面上的点力、夹具有效性、click 行程 |
| T4 v1 | 26 | 刚体球状态、`cuda_rigid_dynamic_force` 和 probe/link pair 冲量 |
| T4 v2 | 26 | articulation link 状态、CUDA position targets 和同类冲量查询 |

给刚体或 link 施加点力时写力和关于 COM 的力矩 `(point − COM) × force`。统一几何坐标与 COM
坐标，使用 `cuda_rigid_dynamic_{force,torque}` 或 `cuda_rigid_body_{force,torque}`
及对应 apply，明确清除当前步未施力的槽。第三方 wrench 与广义 qf 分别管理。先用离心施力与
同力无力矩的对照校核符号、单位和下一步零命令，再运行冻结套件。用实时 GPU q/qd、局部 root/link
或 ball 数据生成与 CPU 同定义的行程、信号、角度、回中时间和 joint limit excess。

GPU pair/body API 可提供指定对象在上一个完成步的净三维冲量。
`score_case` 的 T4 v1/v2 需要 `gamepad_internal_pairs == 0`。CPU 值是
`get_contacts()` 中两端皆为同一手柄 link 的 contact record 数，净冲量为零可能对应多个相消点或零冲量点。
冻结执行器的 probe manifold 字段 `position_m`、`normal`、每点 `impulse_ns`、
`separation_m`（以及由它们得到的点数和最大穿透）在 GPU 接口中不可读取。
T4 的 `contact_observed` 是附带字段，保留原义为 null，另记 `probe_pair_impulse_observed`。
T1、T2、cone 和 **T3v2** 的冻结判据无需这些 manifold 数据。旧 T3 的压头点数和逐点法向投影
只适用于旧 T3 的接触窗口。

为保留 T4 内部接触判据，逐用例检查生产手柄各实际 simulation shape 的碰撞组和非 trigger 属性。
a6 在 `physx_system.cpp:223` 安装 `TypeAffinityIgnoreFilterShaderGpu`；对同一手柄的所有
形状对，若共同 word2 bit31 及低 16 位 word3 标识均经过读回确认，`filter_shader.hpp`
保证拒绝这些碰撞对。只有上述条件完整成立且 pair 冲量交叉检查无反例时，才能给冻结零接触判据
提供由过滤规则证实的零，并在报告中标注证据类别。非零 pair 冲量可证实内部接触失败，
完整 contact record 数仍不可测。无法确立零时，该项记为未知，已有其他冻结判据失败的用例仍记失败。
GPU 加载保留调用方已有的 word3 高位子场景标识；其余碰撞位的生产语义沿用资源，隔离用例验证
非零偏移和已有场景标识下真实 probe/pad 可接触，以及没有跨 env 冲量。

CPU 以包含 H-1 的 `main@96768dc` 为基线，在相同 a6、资源、场景参数和 CPU 主机上跑完全部六组
用例及两种 dt。执行前核对冻结协议和资源哈希，按 case id 和 step 对物理数据、浮点二进制值、
状态、判据和 native 配置读回做精确比对。路径、计时等运行元数据单独报告。
CPU 代码或 GPU 实现引起的任何 CPU 结果差异触发停止。若 CPU 入口提前停止，收集剩余用例的
独立复现并记录入口原始状态。

GPU 对六组用例分别以 N=1 与 N=64 运行。批次内每个子场景复现同一 case 并独立执行冻结评分，
将每个 env 的结果与单 env 对齐。
差异时用同 offset 的单 env 和置换子场景顺序作对照，区分世界坐标精度、行映射和 batch 累积误差。
报告每步长、用例和 env 的已执行/通过/失败/无法评分、数值及首个分歧。
暖启动、接触、阈值跨越等原因先从轨迹定位，再用只改变一个条件的对照确认。
生产实验使用 a6 的 Python 3.11 环境与 CUDA Torch。

### a6 验收结果

在 1 ms 与 4 ms，CPU 基线和任务分支的冻结物理记录逐字节一致。每个步长下，
GPU 单环境的 86 个用例及 64 环境批次的 5504 个环境级用例都与 CPU 的判定一致。
T1 为 6/6、T2 为 12/12、圆锥为 6/6、T3v2 为 10/10，T4 v1 和 v2 各为 25/26。
各步长和 T4 版本的唯一失败为 Pair，稳定保持窗中的最小信号低于 0.95。GPU 的触发后保持轨迹、
球的停止条件与接触力仍可与 CPU 不同。
四环境原生相机与各自 CPU 位姿图像的平均 RGB 误差不超过 0.000080（0–255）。

在已准备资源的 checkout 中可以直接运行。分别选择 `--dt .001` 或 `--dt .004`，
并使用不同输出目录。每组保存环境级判定、引擎读回和按步数组。

```sh
python -m tests.acceptance.robotwin.gpu_acceptance --dt .001 --envs 64 --output build/gpu-a6-1ms-n64
```
