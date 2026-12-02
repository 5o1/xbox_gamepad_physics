# Isaac Lab 3.0 后端预览

从 v0.6.0 起，Isaac 后端预览使用外部 Python 3.12、Isaac Lab 3.0.0、Isaac Sim 6.2.0 和兼容的 PyTorch。Linux x86_64 使用 NVIDIA 测试基线 595.58.03 或更新的驱动。试跑环境使用 PyTorch 2.11.0（CUDA 13.0）和驱动 595.99.02。项目使用 Isaac Sim 的 PhysX 后端。默认 SDF 间距为 0.5 mm，CoACD 用于对照。[Isaac Lab 3.0 安装说明](https://isaac-sim.github.io/IsaacLab/v3.0.0/source/isaaclab/installation.html) · [Isaac Sim 6.2 驱动要求](https://docs.isaacsim.omniverse.nvidia.com/6.2.0/installation/requirements.html)

Isaac Sim 5.1 与 Isaac Lab 2.3.2 的环境继续使用 v0.5.1。新版本采用 Lab 3.0 的 PhysX 资产类、张量视图和索引写入接口，维护旧版本需要另一套运行时适配及验收。

## 安装与公共输入

在已选平台解释器中安装，或创建继承该环境的临时 venv：

```sh
/path/to/isaac-python -m venv --system-site-packages ./isaac_preview_env
./isaac_preview_env/bin/python -m pip install \
  "./xbox_gamepad_physics-VERSION-py3-none-any.whl[build,isaac]"
```

将 `VERSION` 替换为 wheel 的版本。`[isaac]` 为环境标记，平台依赖由调用者安装。`[build]` 只提供公共构建依赖。
平台解释器、动态库目录、GPU选择来自调用者自己的现有环境或私有 site 配置，不写入源码。

普通环境执行 `build-resources --backend isaac` 会明确报需要 `isaac_app` / AppLauncher。
通用入口不会自动启动平台。原生构建入口是
`xbox_gamepad_physics.isaac.build_usd`，必须先由调用者启动 AppLauncher，再导入 pxr/原生模块。

## 在平台进程中构建并加载

下面展示专用 API 路径。输入 zip 是普通发布附件；公共描述仍由同一份包内生成器产生。
根部 `fixed` / `free` 在生成时选择。下例使用 1 ms 物理步长，`visualizer="none"` 用于无界面运行。生产配置采用 TGS，并在每次求解器迭代施加外力。

```python
import json
from pathlib import Path
from isaaclab.app import AppLauncher

app = AppLauncher(visualizer="none").app
try:
    from isaaclab.sim import SimulationCfg, SimulationContext
    from isaaclab_physx.physics import PhysxCfg
    from xbox_gamepad_physics import prepare_resources
    from xbox_gamepad_physics.backends.common.appearance import (
        bind_appearance_to_motion, load_appearance,
    )
    from xbox_gamepad_physics.backends.common.collision import load_collision_sources
    from xbox_gamepad_physics.backends.common.physical import load_physical
    from xbox_gamepad_physics.isaac import (
        bind_articulation, build_usd, make_articulation_cfg,
    )
    from xbox_gamepad_physics.motion import motion_from_dict

    resources = Path("./gamepad_resources").resolve()
    prepare_resources(
        backends=("robotwin",), targets=("common_physical", "sim_visual"),
        resources=resources,
        archive=Path("./xbox_gamepad_physics-resources-VERSION.zip"), offline=True,
    )
    common = resources / "common/xbox_one_s"
    motion = motion_from_dict(json.loads((common / "motion/full_controls.json").read_text()))
    physical = load_physical(resource_directory=common / "physical")
    kinematics = json.loads((resources / "kinematics/xbox_one_s.json").read_text())
    appearance = bind_appearance_to_motion(
        load_appearance(directory=common / "visual"), kinematics, motion,
    )
    artifact = build_usd(
        resources / "usd/fixed.usda", motion=motion, physical=physical,
        appearance=appearance,
        collision_sources=load_collision_sources(directory=common / "collision"),
        visual_directory=common / "visual", root_mode="fixed",
    )
    sim = SimulationContext(SimulationCfg(
        dt=0.001, device="cuda:0",
        physics=PhysxCfg(solver_type=1, enable_external_forces_every_iteration=True),
    ))
    cfg = make_articulation_cfg(
        artifact.usd_path, motion=motion, physical=physical,
    )
    native = cfg.class_type(cfg)
    sim.reset()
    native.update(sim.get_physics_dt())
    pad = bind_articulation(native, motion=motion, physical=physical)
    print(pad.gamepad_state().channel("south"))
finally:
    app.close()
```

将示例资源 ZIP 的 `VERSION` 替换为对应的发布版本。调用者持有应用、场景、重置和步进生命周期。已有场景可用同一 `make_articulation_cfg`，在重置后绑定。项目的 `Pose` 和批量根姿态仍使用 WXYZ，适配器在 Lab 的 XYZW 边界做转换。直接读取 Lab 状态时用 `.torch` 获取 PyTorch 张量视图。[Lab 3.0 迁移指南](https://isaac-sim.github.io/IsaacLab/v3.0.0/source/isaaclab/migrating.html)
不要把状态同步当接触按压；`isaac.step` 是原生 flush/step/update 的便利包装，没有步后关节修正。
Lab 3.0 的加载方法见上例。冻结用例及评分位于 `tests/acceptance/`。

## click 运行时预压及生命周期

公共链为`controller_body → click（壳体系−Z）→ x → y → stick`。圆锥闭环接在随click平移的框架和杆端之间，只限制倾角，不锁住前置click平移。

原生force drive的click目标为0，刚度/阻尼沿用公共输入；另由公共`k × neutral_target`得到−7.4 N原生关节力。因此静态恢复律为`−7.4−1000q N`，click行程0–.4 mm，ABXY行程1.22 mm。10.4 N是弹簧drive的原生力限，额外预压不属于同一drive限幅；不声称任意高速下与单一总力限完全等价。硬件未知干摩擦/armature仍为null。

`make_articulation_cfg`返回带专用`class_type`的配置。直接创建用`cfg.class_type(cfg)`；`InteractiveScene`会自动使用此类型。资产的物理初始化回调在原生缓冲区/actuator可用后，一次设置Lab effort buffer并提交native effort。普通循环继续`write_data_to_sim()`；该函数每步覆盖原生effort，但使用持久buffer，所以预压不会丢失。调用方若为click覆盖新的effort target，须在新命令中保留−7.4 N偏置。

USD 中的零目标弹簧由运行时预压补齐。使用 `cfg.class_type(cfg)`，在资产初始化时安装预压。绑定 handle 同时恢复全部被动位置目标。Lab 3.0 试跑在绑定前读回了预压，并验证普通资产重置后仍保留。完整停止再启动时的重装逻辑来自初始化回调，仍待单独实测。

## Sim 6.2 试跑的接触验证

在生产 GPU PhysX 配置下，1 ms 的冻结 v1、v2 探针各通过 26/26，探针姿态和控制器关节位置均为有限值。H-1 使用严格评分后的 4 ms v1、v2 分别通过 19/26 和 20/26。v1 的 Pair 和六个倾斜用例未通过。v2 的 `right_x_pos`、`right_x_neg`、`right_y_neg` 数值发散，`left_y_neg` 执行出错，Pair 和 `right_y_pos` 未通过物理评分。4 ms 仍有接触失败和数值发散，预览建议使用 1 ms。

## 历史证据与未完成边界

以下是 2026-11-07 的历史源码验证，使用旧版 Isaac 平台和当时的冻结公共输入。[Isaac 验收摘要](../tests/acceptance/isaac/data/source_native_20261107.json)

- 原登记T1为6/6、T2为12/12；T3单点外力v2新模型10/10。旧小球版夹具无效，不作物理结论。
- T4完整26项为23通过：历史22项全部保持，L3新增通过（保持最小值约.972153）；Guide=.931170、Pair=0、R3=.949565874仍失败。R3不足.95，未四舍五入或放宽阈值。
- 单点v2旧模型没有出现预期低档误按；两侧正对照均失败。右侧正对照末半秒最小值约.332497，并非零；旧低档零信号不能证明其物理正确。
- 数值沿用4 ms、TGS、原生articulation32/1读回、SDF .5 mm；.998余量对应22.954°，公共上限仍23°。没有采用其他后端的数值设置。
- 旧补偿链曾有23.001294°瞬态；新click前置链没有任意负载下严格逐子步23°保证。以前的稳态加载结果不能自动算作新链的完整限位资格。
- 旧free/N=1024行排列根位置差4.2915 µm超过原3 µm；新配置完整批量/扩展曲线未复验。单实例预压与fixed/free读回不能替代大批量资格。
- RTX实时ABXY可能较模糊，路径追踪更清楚；PreviewSurface不完全等价于源glTF全部高光语义。

可加载、信号读回、点力检测与接触就绪分开；本后端继续preview，不声称硬件标定或RL性能。验收入口和原协议见[Isaac检测说明](../tests/acceptance/isaac/README.md)；公共资源导入见[importing.md](importing.md)。
