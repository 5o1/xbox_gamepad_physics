# RoboTwin 本轮修复交付

本轮修复已实现，并在独立配置下完成原判据验证。交付资源为 `build/experiments/stick_click_threshold/robotwin_candidate/resources_ready/`，使用原公开 `load_into_scene` API。它由正常 DAG 构建入口生成，包含选择的 calibration 和构建 receipt；公开加载与非零信号往返已经实际执行。

回中曲线指“偏转角度与回正力矩的关系”。本轮最终配置保留原线性回中弹簧，没有采用先前的 tanh 诊断代理曲线。修复重点是阻力的原生实现、角度限位和明确的求解数值条件。

## 改动和配置

- SAPIEN a2 修复原生角锥只写角度、未启用 swing motion 的实现缺口；现用纯角度限位替代此配置中的距离闭环，保留 click 平移自由度，角度仍读取公共23°定义。
- 四个 tilt 关节的旧系数清零；独立兼容拟合选定 static/dynamic effort 为0，粘性系数 b 为0.0018707873827064705 N*m*s/rad。它经原生隐式 drive damping 实现，总 D 约0.002104635816 N*m*s/rad。getter 中 native friction 的 viscous 为0，没有重复施加。
- 该映射与原弹簧共用 drive force_limit；未饱和范围内对应线性粘性项，饱和范围及观测限制保留在报告。
- 资源中显式采用本 articulation 的64/16迭代。全局配置和球体属性未改；PhysX求解组可受组内最大迭代值影响。默认10/1的孤立对照另存，没有冒称它通过。
- click 的7.4 N阈值近似、1000 N/m弹簧、0.4 mm行程、ABXY实测行程及公开信号定义保留。controller/state与死区未更改。

这些是有来源、单位和选择记录的仿真兼容配置；真实硬件参数仍未识别。配置在验收前冻结，SHA256为 `cd6dd15ca0cf1d89799aa01883d3613497056994f47e4611426ecab9ed54ddae`。数值政策的具体依据另见 `EVIDENCE_CLARIFICATION.json`，避免把它与摩擦拟合族混为一谈。

## 实际验证结果

主监督者从保存的原始轨迹重新评分，结果在 `LEAD_INDEPENDENT_REVIEW.json`：

| 项目 | 结果 |
|---|---|
| T1：不同倾角的按压力扫描 | 6/6 |
| T2：不同力档保持 | 12/12 |
| 圆锥、回中与匹配无锥对照 | 6/6 |
| T3 v2：侧推低力误按及高力正对照 | 10/10 |
| T4：原26项接触套件 | 23/26，原通过项无退化 |

圆锥自由释放的回中观察窗内，六组最大残余倾角约0.0014°（小于0.002°），原标准为0.1°。T3低力保持信号不超过0.05，高力正对照达到0.95。旧模型在6 N两侧约0.054/0.057，超过低力界；新配置的相同测试通过。

评分器的一处实现错误已经定位并修复：原书面要求为斜推≤23.1°、单轴22.9–23.1°，旧 runner 把单轴下限也用于斜推。当前正式评分函数遵循原文本，未改 protocol 数字；旧 false 结果保留，新结果从相同轨迹重算。去掉角锥后的同载荷斜推对照分别约26.975°/24.998°，证明该测试能区分限位效果。

正常 DAG 新产物与已测快照的 URDF、motion和17个引用网格一致，20关节实际 native 策略、qf与64/16读回一致。common collision manifest 的差异仅为清理已删除GPU接口后的使用说明。依赖摘要、公开加载、信号 smoke 和实际运行命令见 `LEAD_READY_HANDOFF.json`。

## 当前工作目录中的使用

运行环境需要 Python3.10 和 `sapien==3.0.3+concon.physx5.6.1.a2`。wheel位于同级SAPIEN仓库dist目录及本轮 `engine_cone_a2/wheelhouse/`，SHA256为 `79268f3d04fc9f25af6b43a6f525c096823c9b13db54ce415a86919b162e913e`。当前已验证的私有解释器是 `/tmp/xgp-robotwin-candidate-a2/bin/python`；它不是重启后永久保留的环境。

在当前仓库运行既有调用方之前，选择交付资源并使用当前源码：

```sh
export PYTHONPATH="$PWD/src:$PWD"
export XBOX_GAMEPAD_PHYSICS_RESOURCES="$PWD/build/experiments/stick_click_threshold/robotwin_candidate/resources_ready"
```

在调用方自己创建的 CPU SAPIEN scene 中，继续使用原接口：

```python
from xbox_gamepad_physics.robotwin import load_into_scene

gamepad = load_into_scene(scene, pose, fixed_root=True, collision="sdf")
```

CPU物理可以配合GPU渲染。GPU物理的click预压仍未提供；加载器会清楚报告这一限制，不使用已删除的GPU preload函数。

复现入口和构建环境依赖在本轮 `README.md`、`COMMANDS.md` 与 `reproduce.sh`。资源变旧或缺失时，正常资源准备需要 `[build]` 依赖；本次预备好的 `resources_ready` 已在只有运行依赖的a2环境验证命中构建receipt并直接加载。原实验快照 `resources_a2` 保留用于历史追溯，不作为无准备记录的默认使用入口。

## 保留的边界

- Pair/L3/R3仍是原球形探针接触套件的三个失败项，未记为通过；与T1/T2、点力T3中可按下和低力不误按的结果分别报告。
- 默认10/1对照为21/26，View/Menu/Guide退化。64/16是本次明确的数值配置，后续调用方应按其场景观察求解组成本和响应。
- 独立保留工况与旧模型仍有差异：240 Hz shake的raw峰约0.01143，旧模型约0.01010；960 Hz静置的raw峰也不同。它们未参与重新挑参数，不宣称新旧动力学全等。
- 双轴 drive 命令超过允许角度、同时施加12 N的额外压力诊断，click仍未满0.95。该夹具的单轴驱动力矩上限为10 N*m，与正式圆锥的约2.91 N侧向载荷不同。数据完整保留，不将正式套件通过扩展成任意过载状态都正确。
- 图为实际碰撞网格与实测姿态的几何示意，非原生渲染外观验收；20张T3图已按原要求复制到Pictures目录。外观资产及几何身份没有替换。

引擎角锥64例、CPU摩擦/量纲/生命周期、GPU状态短测及真实RoboTwin reset另见 `engine_cone_a2/REPORT.md`。本轮未提交、推送或发布，正式发布的物理记录和其他后端没有被这份独立配置覆盖。
