# 源码调查笔记（供主报告引用）

本机直连 `raw.githubusercontent.com` 曾 TLS EOF；`api.github.com/contents` 直连成功后获取原文件，未用本机代理。`source/` 保存调查所用少量单文件源码及原许可证（不是完整仓库）。以下行号以原文件 `nl -ba` 为准，网页抓取器可能折叠空行。

## 版本链

- [SAPIEN 3.0.3 cmake/physx5.cmake L5](https://github.com/haosulab/SAPIEN/blob/3.0.3/cmake/physx5.cmake#L5) 为 `105.1-physx-5.3.1.patch0`；L32-36 默认Linux release预编译包。
- 上游 NVIDIA-Omniverse/PhysX tag `105.1-physx-5.3.1` = commit `85befb639eb736bc8ec7d4a2e9726ec2ab1d0434`（GitHub git/ref API确认）。
- **构建来源须单列**：[physx-precompiled patch0 build-linux.sh L1](https://github.com/sapien-sim/physx-precompiled/blob/105.1-physx-5.3.1.patch0/build-linux.sh#L1) clone的是 sapien-sim/PhysX，同tag `branch` 文件值为 `105.1-physx-5.3.1.patch0`。不能仅凭版本号假定二进制完全等于上游tag；核心文件比较结果另报。

## 驱动数学（源码直接确认）

[DyArticulationCpuGpu.h L45-58](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyArticulationCpuGpu.h#L45-L58) 与 [L126-142](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyArticulationCpuGpu.h#L126-L142)：

令 h=驱动计算步长、r=单位冲量速度响应、e=q_target-q_start、Δq=本步已累积位置变化、v=当前相对速度：

```
a=h*(h*k+d), x=1/(1+a*r), B=k*x*h
I_new = I_old*c - x*a*v + x*h*d*v_target + B*(e-Δq)
c=1 (TGS), c=1-x (PGS)
```

这是**隐式积分弹簧约束冲量**，变量名Force在这里实际是冲量。`eFORCE`与`eACCELERATION`计算分支 L90-124；后者按质量响应归一化，不应混用。

[DyFeatherstoneArticulation.cpp L2925-2952](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L2925-L2952)：线性轴直接把 target-current 传给上式；**不把目标clamp到限位**。TGS使用stepDt，PGS使用dt；drive和limit分别构造。L3293 force limit按完整dt变冲量上限。驱动公式没有“误差超过若干mm”分段，也没有maxBiasCoefficient或maxDepenetrationVelocity裁剪。位置误差与k相乘之外还受k相关的x影响；保持k|q_target|相等并不保持求解器系数相等。

## 限位和顺序（源码直接确认）

- [DyFeatherstoneArticulation.cpp L4854-4905](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L4854-L4905)：先friction，再drive冲量裁到±driveMaxForce，再limit，最后maxJointVelocity；TGS的velocity iteration直接复用已累积driveForce，**不会重新解驱动**（L4873）。扩大velocity iterations因此未必改变此问题。
- [L4745-4808](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L4745-L4808)：limit使用当前与预测 Δq+v*h，单边low/high冲量分别累积；已穿透时position iteration按 invDt*erp 修正，预期越界则按距离/h限制速度；没有接触的maxDepenetrationVelocity参数参与这里。
- [L1557-1571](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L1557-L1571)：prismatic积分结果被直接投影到[low,high]，**这是状态投影，不是目标截断**。
- [L1120-1143](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyFeatherstoneArticulation.cpp#L1120-L1143)：TGS线性deltaMotion使用投影后的 newPose-prePose。
- [DyTGSDynamics.cpp L2576-2598](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyTGSDynamics.cpp#L2576-L2598)：无接触最小articulation的TGS每个position iteration解内部约束后更新位置，最终存速度，再做velocity iterations。含接触分支L2606-2658同样交替求解与子步积分。PGS入口DyFeatherstoneArticulation.cpp L3420-3452以完整dt建约束。

`maxDepenetrationVelocity`出现在DyTGSDynamics.cpp L167/L247等接触solver body路径，不是上述articulation spring误差阈值。未找到drive上的名为maxBiasCoefficient的按位置误差截断；不能把“没有找到”扩大到整个PhysX所有类型约束均不存在。

## 需要谨慎的推断

L4900-4905把drive与limit增量合计后，仅总增量非零才更新driveForce记账。它是值得源码插桩观察的分支，但**不能仅凭这一if定为bug或本例精确根因**。目前可确认的是驱动/单边限位的顺序、TGS的子步投影与累积冲量会改变有限迭代响应，误差偏移不是孤立变量；还应考虑x、h与质量。

同目录 `scalar_replay.py` 是无接触、固定根、单线性轴的数学转录实验，按源中顺序逐迭代算drive与limit，并投影q。它在12N、目标-7.4mm时重现一帧内约0.4mm→0.4mm→0→0，帧末q=0；不是静态弹簧力超过12N。**该简化转录尚未准确匹配native近目标起动阈值，不是插桩结果，不能声称已证实native子步同样轨迹。** 用于提出下一项可证伪实验：native记录每个position iteration的q、v、driveForce、low/highImpulse；支持条件为帧内往返且帧末落下限，反例为native始终q=0无内部往返。

## 广义力生命周期

- [SAPIEN 3.0.3 articulation.cpp L325-333](https://github.com/haosulab/SAPIEN/blob/3.0.3/src/physx/articulation.cpp#L325-L333)：CPU setQf写cache jointForce并applyCache(eFORCE)；GPU direct API普通set_qf直接抛unsupported。
- [PhysX PxArticulationReducedCoordinate.h L202-209](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/include/PxArticulationReducedCoordinate.h#L202-L209) 明确jointForce每帧持续到再次修改。不是link.add_force一帧清零语义。
- [SAPIEN physx_system.cpp L241-281](https://github.com/haosulab/SAPIEN/blob/3.0.3/src/physx/physx_system.cpp#L241-L281)：CPU/GPU step没有调用方清qf。
- [L895-915](https://github.com/haosulab/SAPIEN/blob/3.0.3/src/physx/physx_system.cpp#L895-L915)：GPU须cuda_articulation_qf buffer + gpu_apply_articulation_qf，底层applyArticulationData(eJOINT_FORCE)。是否跨step保持应以GPU实测补齐，而不是把CPU普通set_qf可用性移植过去。
- [DyFeatherstoneForwardDynamic.cpp L1885-1894](https://github.com/NVIDIA-Omniverse/PhysX/blob/85befb639eb736bc8ec7d4a2e9726ec2ab1d0434/physx/source/lowleveldynamics/src/DyFeatherstoneForwardDynamic.cpp#L1885-L1894) 每帧使用持久articulationData jointForces。休眠、reset或上层控制循环主动覆盖另论。

## 后续版本核对与数值转录限制

已用GitHub contents API读取 sapien-sim/PhysX patch0，对照四个核心文件 DyFeatherstoneArticulation.cpp、DyFeatherstoneForwardDynamic.cpp、DyArticulationCpuGpu.h、DyTGSDynamics.cpp，均与上游tag逐字节相同；SHA256见 source/version_comparison.json。该结果只覆盖这四文件，不声称整个二进制无额外差异。

scalar现采用诊断假设cfmScale=.025，即有效cfm=.025*100=2.5。实际cfm源于Articulation.cpp L4287乘invLengthScale，再在ForwardDynamic.cpp L922乘最大线性响应。这个值未在native fixture读回，不能据此声称精准转录；需以native参数读回核定。脚本用6s扫描与主实验一致。
