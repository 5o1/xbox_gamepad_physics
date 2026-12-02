# 公开讨论与按钮/开关实例（2026-11-06，供主报告合并）

仅作只读调研；GitHub小文件通过本机 `curl --noproxy '*'` / API contents 读取，未安装依赖、下载大资产或运行他人代码。搜索索引可能过期，以下区分实际源码、论文和论坛建议。

## 可核实的实例

### MetaWorld：MuJoCo 被动预压弹簧按钮 + 软件成功阈值

实际读取 main 树 commit `c0dafaf1557f31cad3b96ba2b62462f45638f5a5`，文件 blob `388bf95f437e90c449ac5c333c21c3d646c099b1`：
[buttonbox.xml L12-L20](https://github.com/Farama-Foundation/Metaworld/blob/c0dafaf1557f31cad3b96ba2b62462f45638f5a5/metaworld/assets/objects/assets/buttonbox.xml#L12-L20)。L13 mass=.01 kg；L14 slide joint `axis="0 -1 0"`, `springref=".5"`, `range="-0.06 0"`, `stiffness="0.5"`, `damping="1"`。因此弹簧平衡点在限位外；按SI解释，q=0的被动弹力是0.25 N，随q变化，不是严格恒力。无需应用代码每步计算弹力。这里6 cm行程、低刚度和当前0.4 mm/7.4 N不是同一参数尺度；不能据此断言 PhysX 行为相同。

实际读取 env 文件 blob `b63eb757ff2f3c20f9a2546048f1f6f5dbc62398`：[sawyer_button_press_v3.py L60-L83](https://github.com/Farama-Foundation/Metaworld/blob/c0dafaf1557f31cad3b96ba2b62462f45638f5a5/metaworld/envs/sawyer_button_press_v3.py#L60-L83)。L74 `success = obj_to_target <= 0.02`，L139采用按钮与目标沿y方向距离；奖励另有阈值。**按钮运动/回复由物理，任务成功由代码**；未见弹片跳变、电路或接点物理模型。

### ManiSkill：旋转 faucet switch，摩擦/阻尼 + 角度成功判定

实际读取正式仓库 `mani-skill/ManiSkill` 当前 main：
[turn_faucet.py L104-L119](https://github.com/mani-skill/ManiSkill/blob/main/mani_skill/envs/tasks/tabletop/turn_faucet.py#L104-L119)，文件 blob `021974c5009318aaeeafc40a2fde1807aba16f3f`。
所有faucet关节设friction=1、drive k=0,D=10；目标switch joint随后覆盖friction=.1、k=0,D=2。L142读取限位；[L185-L189](https://github.com/mani-skill/ManiSkill/blob/main/mani_skill/envs/tasks/tabletop/turn_faucet.py#L185-L189)取目标switch qpos，再按angle_dist<0标记success。**原生关节接触运动+摩擦阻尼，代码判定角度目标；不是预压按钮，也不含机械自锁弹片**。该例是旋转开关的实际做法，不能作为按压阈值标定证据。链接main有漂移可能，读取时文件blob如上。

### RoboCasa / robosuite / MuJoCo：咖啡按钮接触触发软件状态

实际读取正式仓库迁移后地址 `robocasa/robocasa`（旧 `ARISE-Initiative/robocasa` API 返回404），[coffee_machine.py L68-L92](https://github.com/robocasa/robocasa/blob/main/robocasa/models/fixtures/coffee_machine.py#L68-L92)，blob `35da25d20fac0bc746929f6e15d36ca388afc81f`。
L76-L83 对机器人gripper与start_button geom做 `env.check_contact`，L85-L86 第一次接触后 `_turned_on=True`，后面切换咖啡液体可视site。这里**开关和出液状态是脚本逻辑**，不是接点/液体的全物理求解；这个方法未要求按压位移或7.4 N门槛。未下载完整fixture资产，按钮是否还有独立滑动关节不能由这个Python文件单独判定。

### PhysX/Isaac Gym：PartManip 论文按钮关节 + 行程阈值

[CVPR2023 PartManip 补充材料 §1.2、§1.4，PDF第1页](https://openaccess.thecvf.com/content/CVPR2023/supplemental/Geng_PartManip_Learning_Cross-Category_CVPR_2023_supplemental.pdf)。作者采用Isaac Gym，drawer/button用slider joint，door用rotation joint；cabinet DOF stiffness=20、damping=200、friction coefficient=5，另提slight recovery force=.1。**论文没有在这段说明恢复力单位、目标偏移、每步API或实现代码，不能补写这些细节**。PressButton成功为超过最大按压深度50%。因此可以确认**关节动力学配合软件行程成功标准**，不能证明其实现真实接点、弹片或7.4 N静态起动力。参数是研究基准设置，不是可直接采用的手柄物性。

### Isaac Sim：prismatic spring + 独立视觉缩放（建议而非按钮成品）

[How to simulate the spring in Isaac Sim?](https://forums.developer.nvidia.com/t/how-to-simulate-the-spring-in-isaac-sim/238123)，2022-12提问、2023-03 AlesBorovicka回复。提问者称prismatic已能做压缩和回弹，回复建议保留prismatic物理，用轴向缩放单独呈现弹簧外观。**这是一种原生关节动力学+代码视觉更新的建模建议，未给按钮资产、预压力标定或具体target**。视觉动画不等于真实螺旋弹簧/弹片接触。

未找到、下载并核实符合本任务参数尺度的官方 PhysX/Isaac Sim/Isaac Lab 按钮成品资产；不能宣称这些平台均有已验证7.4 N按钮示例。以上PhysX家族的实际按压任务证据来自Isaac Gym PartManip论文；Isaac Sim条目只作为建议。

## 相关公开讨论及适用边界

|来源|找到的内容|对当前根因的意义|
|---|---|---|
|[PhysX Discussion #370: Soft joint limits](https://github.com/NVIDIA-Omniverse/PhysX/discussions/370)|2025-02报告D6 soft-limit damping异常，2025-10 NVIDIA答复指出soft-limit冲量被错误限制为非负，CPU ExtConstraintHelper/GPU PxgConstraintHelper改动可修复|是**非articulation软限位**，不能把该bug套在本任务hard articulation drive+limit上；说明应核对实际求解路径|
|[PhysX Issue #227: Incorrect default for eDRIVE_LIMITS_ARE_FORCES](https://github.com/NVIDIA-Omniverse/PhysX/issues/227)|D6 joint默认force/impulse标记问题|与已核实SAPIEN显式置flag的articulation不同，不解释当前现象|
|[旧PhysX Issue #531](https://github.com/NVIDIAGameWorks/PhysX/issues/531)|revolute target从-pi跳到pi造成巨大误差，讨论unwrapped articulation angle|角度编码问题，与prismatic远负目标不同|
|[Isaac Sim switch/button thread](https://forums.developer.nvidia.com/t/simulating-a-switch-or-button-in-isaac-sim/337134)|2025-06/07，用户用fixed/revolute建开关；NVIDIA检查后称开关几何与housing/wall碰撞妨碍旋转；询问contact sensor是否够用|说明可用传感器/逻辑触发，或修机械几何；未证实本任务求解器根因|
|[Does IsaacSim support soft joint limits?](https://forums.developer.nvidia.com/t/does-isaacsim-support-soft-joint-limits/311045)|2024-10 NVIDIA答复articulation不支持soft limits|不能把普通joint soft-limit参数作为articulation原生弹簧替代|
|[IsaacLab Discussion #4443](https://github.com/isaac-sim/IsaacLab/discussions/4443)|2026-01讨论spring-damper，回复列drive/独立机构等建议，回复自己明确still under review|仅线索，非验证过的预压按钮方案；其单位和建议不能替代固定版本源码|
|[SAPIEN Discussion #257](https://github.com/haosulab/SAPIEN/discussions/257)|GPU rigid_body/rigid_dynamic buffer与link force/contact查询边界|提醒不同force API和CPU/GPU能力不同，未讨论远目标锁死|
|[MuJoCo Discussion #2235](https://github.com/google-deepmind/mujoco/discussions/2235)|维护者建议用fixed tendon对串联关节角之和施加范围限制|原生弹性关节/约束分离建模线索，非PhysX复现|
|[MuJoCo Issue #2742](https://github.com/google-deepmind/mujoco/issues/2742)|请求spring-damper recoil力上限；作者尝试actuator+forcerange|被动弹簧与带力限actuator语义不同；未见维护者确认完整解决|
|[MuJoCo Discussion #3494](https://github.com/google-deepmind/mujoco/discussions/3494)|5-bar closure与spring互相竞争，答复要求最小MJCF进一步定位|邻近约束竞争现象，未证明本任务根因|
|[Unity articulation discussion page12](https://discussions.unity.com/t/featherstones-solver-for-articulations/768851?page=12)|2020用户称limited prismatic target在Unity端被clamp，因而无法表达车悬架预压|年代/包装层不同；**不能据此断言SAPIEN3/PhysX5同样clamp**|

## 搜索范围与未找到内容

2026-11-06使用中立词及组合：`articulation drive target outside joint limits`、`preloaded spring PhysX/SAPIEN`、`joint drive preload Isaac`、`button switch modeling`、`button spring stiffness`；限制站点检索了NVIDIA-Omniverse/PhysX issues/discussions、旧NVIDIAGameWorks/PhysX、NVIDIA开发者论坛、isaac-sim/IsaacLab issues/discussions、haosulab/SAPIEN issues/discussions、google-deepmind/mujoco issues/discussions，并按库检索ManiSkill、MetaWorld、robocasa源码。GitHub搜索索引不完整，不能将“未检出”写成“绝无相关issue”。本轮没有找到公开维护者帖子直接解释SAPIEN3.0.3中本任务远负目标零行程；直接根因应以固定版本源码与本轮实验为准。

一个搜索结果 `TarunTomar122/reset-codex-button/README.md` 声称ManiSkill spring-loaded prismatic按钮，但当前仓库main没有 `reset_env/reset_button.py`，contents API404，页面内容与索引不一致。因此**不列为已核实按钮实现**，不引用其训练结果。
