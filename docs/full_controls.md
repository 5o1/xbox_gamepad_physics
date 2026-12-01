# 完整控件物理资产

`full_controls` 是 Xbox One S 的首版完整物理 profile，同时提供
RoboTwin/SAPIEN 和 MuJoCo 资源。它覆盖 20 个活动关节、21 个游戏通道和一个 Pair
物理事件。当前数值用于仿真与训练启动，尚未替代真实手柄测量。

## 机构

- 左右摇杆：每侧两个倾斜转轴和一个沿杆轴的按压关节；
- D-pad：共享帽体的水平、垂直两级摇摆关节；
- LT/RT：独立转轴；
- ABXY、LB/RB、View、Menu、Guide、Pair：独立直线关节；
- 手柄机身：固定根节点；
- Pair：输出 `pair_bind_connect`，不占游戏张量通道。

运动方向、轴心和行程来自已归档 artist animation profile。摇杆参考扭矩、摇杆点击、
正面按钮和肩键参考值来自 `references/catalog.json`。扳机、D-pad、质量分配、接触材料和
1.5% 单向控件预紧均在 `references/full_controls.json` 中标明适用范围和
替换条件。真实测量与统一人工检查项目记录在 `docs/pending_user_review.md`。

双摇杆使用 `0.02` 的二维径向死区（2026-10-12 负责人选定的仿真设置，不是实测值）；
死区以内归零，死区以外保持原值，不重新缩放。摩擦系数仍为 `0.1`：
回中后可能停在归一化约 `0.005–0.0101` 处，`0.02` 为这类残留留出余量。
此前 `0.01` 设置和2026-10-09晃动实验依据保留在参考记录及历史报告中。
双扳机、按钮和 D-pad 继续使用 `1e-4` 清理求解器残差。Microsoft XInput
把实际 dead-zone 交给应用处理，并把死区外归一化列为可选；SDL3 返回轴状态，W3C
Gamepad 对轴做线性归一化。因此游戏侧 dead-zone 将作为独立策略配置，不写进原始设备层。

数字键（ABXY、View/Menu/Guide、L3/R3、LB/RB）和十字键四个方向在
`GamepadSignalController.encode` 完成归一化、拆分、死区和径向处理后，统一按触点闭合输出：
归一化行程达到 `r_on` 输出1，否则输出0（契约 `sdl3-gamepad-core-v2`）。规则无状态，信号代码里
不加滞回；力的滞回来自物理翻转模型的继电记忆。四个十字键方向独立判断，真正的斜向按压可以
同时闭合两个方向。

`r_on` 取登记翻转曲线快速翻过段 [u_peak, u_valley] 的中点，由控制器在加载时从曲线参数算出；
记录里的 `r_on` 只供审阅，与算出值不一致会报错。负责人 2026-11-29 决定按机构分组推导曲线
（建模选择，推导见 [弹片按键参数](reports/2026-11-19-snap-prototype/SNAP_PARAMETERS.md)）：
硅胶圆顶（ABXY、View、Menu、Xbox）与轻触开关（LB、RB）u_peak=0.35、u_valley=0.75，`r_on`=0.55；
十字键圆顶 u_peak=0.40、u_valley=0.75，`r_on`=0.575。L3/R3 按负责人 2026-11-29 决定（"保持线性模型"）
保留 2026-11-05 的预压线性驱动，没有下降段；它们的 `r_on`=0.55 沿用协议 v3 占位曲线
（u_peak=0.45、u_valley=0.65）的中点，作为建模选择保留，不是从摇杆自己的力曲线算出。厂商资料里真实
圆顶在下降后的谷值附近闭合；这里按负责人规则取下降段中点。负责人2026-11-29决定：不能按到底才接通（物理引擎在
端点剧烈抖动），要取曲线力对行程斜率快的一段，降低刚好停在中间状态的概率。13 个键的阈值来自分组曲线
（建模选择），L3/R3 的阈值沿用占位曲线；都不是1708实测；物理接点和断开位置保持 null 并写明原因。依据记录在
`references/full_controls.json` 的 `signal_policy.contact_closure`。

分组曲线满足 u_peak < `r_on` < u_release < u_valley：在登记的翻转模型下，(u_peak, u_release) 里没有稳定静止点，按下和松开
两个方向都只在翻转时穿过 `r_on`。RoboTwin 后端从 2026-11-29 起由加载器注册翻转继电器（SAPIEN a5 的 CPU 场景自动运行；a3/a4 与 GPU 场景默认关闭、保持生产线性驱动，a3/a4 可用 `pad.enable_snap(manual=True)` 加每步 `robotwin.update_snap(scene)` 开启），协议 v4 的 216 个用例在 1 ms 与 4 ms 下每例只翻转预期次数，见 [RoboTwin 文档](robotwin_backend.md#弹片按键继电器sapien-a52026-11-29)。这一点只对力驱动成立：位置控制的压头可以把键停在 `r_on` 附近。MuJoCo 后端和 Isaac preview 还没有翻转模型，持续施力的键仍可能停在 `r_on` 附近。

已知局限（L3/R3）：摇杆按下是线性预压模型，没有翻转，按住接近阈值的力时，键在按下和松开两个方向
都可能停在 `r_on` 附近。2026-11-29 以前所有键使用占位曲线时的局限：按压时行程穿过 `r_on` 落在
负刚度段；松开时 `r_on` 位于已按下分支的稳定段（u_r_release 到 1），缓慢松开的键可能停在 `r_on` 附近。单一无状态位置阈值无法在按压和松开两个方向都落在不稳定段
（加载段 [0.45, 0.65] 与卸载段 [0.15, 0.30] 不重叠）。备选为：(a) 保留加载段中点 0.55；
(b) 改用卸载段中点 0.225，松开干净但稳压按住时可能停在阈值；(c) 读取翻转模型的继电状态，
违反“信号代码不加锁存”的规则。负责人 2026-11-29 选择 (a)，原话：“1. a”。

`decode_joint_targets` 现在是“按触点状态选择目标”，不是 encode 的逆：闭合映射到满行程，断开
映射到静止位；十字键斜向会投影到摇板径向极限内，保证可达。`encode_travel()` 和各后端句柄的
`travel()` 给出闭合前的连续行程，只作为验收评分用的物理遥测，不是第二种信号配置。
原 0.3 的十字键测试阈值保留在 `signal_policy.superseded_dpad_contact_closure`，只用于重算已录的
v1 数据和冻结验收。

RoboTwin 中四个摇杆倾斜关节的无量纲 PhysX 摩擦系数设为 `0.1`。这是用户指定的
仿真参数，尚未由实物测量确认。

关节拓扑、每轴运动范围、二维径向约束和信号绑定统一发布在
资源根目录下的 `common/xbox_one_s/motion/full_controls.json`。RoboTwin 运行时直接读取该
公共契约，并在 URDF 加载后应用其中的关节限位；backend manifest 不再复制运动约束。
MuJoCo 构建器和运行时信号控制器也读取同一份契约。

## 生成

```sh
python -m xbox_gamepad_physics build-resources
python -m xbox_gamepad_physics status --backend all --profile full_controls
```

依赖图见 `scripts/build_resources.py`。当前 MuJoCo 使用新构建器；历史 `resource_data/mujoco/` 保留溯源，不进入构建。

## RoboTwin / SAPIEN

`full_controls` 默认使用闭合meshbase的SDF碰撞体，RoboTwin extra 固定为 SAPIEN a6（CPython 3.11/3.12）。
CoACD作为显式变体保留：`load_into_scene(..., collision="coacd")` 或实验配置
`gamepad.collision: coacd`，支持3.0.0b1和3.0.3。低版本默认调用报错，
给出升级到3.0.3或显式选择CoACD两条出路，不静默回退。
CoACD 固定为 1.0.14、seed 0、单线程；参数和实测误差见
`references/full_controls.json`。SDF spacing 为 1 mm，需要 SAPIEN ≥3.0.3，不能与
`add_ground` 平面或另一个 SDF 物体碰撞，支撑桌面应使用静态盒子。

两种变体均保留碰撞组 g0/g1，将 g2 加上 `0x80000000` 并设置 g3 为 `0x5842`。
共享忽略位且 ID 相同的手柄内部形状不产生碰撞；手、桌面等外部形状仍按原有
接触类型和亲和组碰撞。十字键、摇杆孔口可触区域约 1–1.5 mm 的外胀已由负责人
于2026-10-11暂时接受；Guide开口覆盖现已由SDF对照确认，CoACD优化留待下一阶段。

运动部件质量来自 meshbase 闭合体积、密度和填充系数；摇杆两层壳先求并集，
完整惯量张量以连杆局部坐标系中的质心为参考点。总质量仍为 0.28 kg。
本次碰撞与质量改动只作用于 RoboTwin `full_controls`。

```python
from xbox_gamepad_physics import load_motion_contract
from xbox_gamepad_physics.robotwin import load_into_scene

motion = load_motion_contract("full_controls")
left_stick_x = motion.joint_by_name["left_stick_x"]

gamepad = load_into_scene(
    scene,
    pose=sapien.Pose(),
    fixed_root=True,
    profile="full_controls",
)

state = gamepad.gamepad_state()
events = gamepad.physical_events()

# 真实手柄或鼠标状态同步到仿真姿态
gamepad.set_gamepad_state(state)
gamepad.set_physical_events({"pair_bind_connect": 0.0})

# 需要由 SAPIEN drive 追踪时
gamepad.set_gamepad_targets(state)
```

非视觉运行脚本：

```sh
xbox-gamepad-physics example export ./gamepad_example
python3.11 ./gamepad_example/run_robotwin.py ./gamepad_example/smoke_full_controls.yaml \
  --resources ./gamepad_resources --set params.steps=2000 --output /tmp/robotwin-full-controls
```

## MuJoCo

The current backend uses MuJoCo 3.16.0 and generated `mujoco/full_controls`
resources. Select the MuJoCo calibration when preparing resources; the artifact's
README and mapping report record its numerical policy and known limitations.

```python
import mujoco
from xbox_gamepad_physics.mujoco import load_standalone
from xbox_gamepad_physics.state import GamepadState

scene = load_standalone(resource_root="./gamepad_resources", fixed_root=True)
scene.gamepad.set_gamepad_targets(GamepadState.xbox_one_s({"south": 1.0}))
mujoco.mj_step(scene.model, scene.data, nstep=8)
state = scene.gamepad.gamepad_state()
shaft_limits = scene.gamepad.tilt_limit_state()
```

Use `fixed_root=False` for a free root. To compose a caller-owned model, use
`make_spec` or `attach_to_spec`, compile in the caller, then bind. Attachment
preserves caller global options; diagnostics report differences from the
recommended numerical settings.

Standalone and acceptance models use `discrete`, 0.0005 s physical steps and
refsafe disabled. One frozen 0.004 s acceptance step contains eight substeps.
Circular stick limits use native tendon constraints, with no post-step state
correction. First-crossing penetration remains possible; strict 23-degree
non-penetration has not been established.

On 2026-10-20, the owner provisionally accepted the measured limit response for
MuJoCo, including the documented first-crossing excess. This item no longer
blocks subsequent acceptance work; the strict capability remains unsupported.

Run the frozen headless contact experiment with the current executor:

```sh
PYTHONPATH=src python -m tests.acceptance.mujoco.run_suite \
  --resource-root ./gamepad_resources --output /tmp/mujoco-acceptance
```

Appearance and recorded-contact inspection use
`examples/mujoco/render_reference.py` and
`experiments/mujoco/render_contact_replay.py`. These are separate from contact
acceptance. The former frozen visual APIs, mocap-probe examples and generators
are preserved as source snapshots in
[`scripts/archive/mujoco_legacy`](../scripts/archive/mujoco_legacy/README.md).

The existing project gamepad overlay can display the recorded MuJoCo canonical
32-value states alongside the videos. See
[`experiments/mujoco/README.md`](../experiments/mujoco/README.md) for export, page
generation and local serving. Pair remains a separate event. The native
acceptance observations include layout/device metadata; no second signal mapper
is needed.

## 历史自动运行记录（非当前后端验收）

- SAPIEN 3.0.0b1：20 关节、21 通道、Pair 事件、2000 步有限；并发命令回读最大误差
  `2.02e-8`；
- MuJoCo 3.15.0：20 关节、20 传感器、21 通道、Pair 事件、2000 步有限；并发命令
  回读最大误差 `1.11e-16`；
- MuJoCo 使用 `discrete` 积分器处理高刚度小质量按钮；只排除了实际诊断到的
  `controller_body` 与 LT/RT 粗略碰撞 proxy 的内部重叠。

这些记录证明资源可以加载、步进和读写信号，不代替用户视觉检查或真实手柄标定。
