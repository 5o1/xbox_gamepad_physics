# SAPIEN 3.0.3 原生圆锥限位原型

正式中文结论：[REPORT.md](../../../build/experiments/stick_click_threshold/cone_limit/REPORT.md)。
这是独立最小 articulation；不导入仓库 src，不包含步后位置/速度修正。

`minimal.urdf` / `fixture.json` 已冻结本次输入，`evidence/source_*` 保留原始证据。
`prepare_inputs.py` 用于**重新取样**当前 build 资源；复现实验时直接使用冻结文件。
三份 `PREREGISTRATION*.md` 分别记录原条件、零摩擦区分实验和速度上限区分实验。
原条件未推到底的结果被保留，没有用隔离夹具覆盖或宣布生产验收通过。

外部依赖：SAPIEN 3.0.3、NumPy；GPU另需匹配的 PhysX
`105.1-physx-5.3.1.patch0` GPU库、CUDA兼容驱动和torch。无需渲染器。
`--gpu-library` 使用与官方 enable_gpu 相同的加载过程，接受已解压的官方库路径。
下载必须先真实IP直连；本地不得用代理，节点只有直连失败后才可使用17891。

在 GPU 节点、已激活正确环境时运行（严格选物理GPU 3）：

```bash
CUDA_VISIBLE_DEVICES=3 python prototype.py --mode cpu --output results/reproduced_cpu
CUDA_VISIBLE_DEVICES=3 python prototype.py --mode gpu --gpu-library /path/to/libPhysXGpu_64.so --output results/reproduced_gpu

# 隔离限位实验；两个诊断政策均未获准写入生产模型。
CUDA_VISIBLE_DEVICES=3 python prototype.py --mode cpu --frictionless-diagnostic --velocity-cap-diagnostic --output results/reproduced_isolated_cpu
CUDA_VISIBLE_DEVICES=3 python prototype.py --mode gpu --gpu-library /path/to/libPhysXGpu_64.so --frictionless-diagnostic --velocity-cap-diagnostic --output results/reproduced_isolated_gpu
```

本次原始逐步数据在 `results/{cpu,gpu,frictionless_cpu,frictionless_gpu,isolated_cpu,isolated_gpu}/`。
每个目录9个CSV（每例2000步）与summary；`SUMMARY.csv`汇总54例，
`ASSESSMENT.json`把无效对照与有效隔离实验分开。getter只返回23°不证明限位已启用。
`analyze.py`读取原始数据汇总并画图；分析不运行物理。`execution.json`记录中断、
预算与节点清理。`evidence/network.jsonl`记录文档下载的直连/回退；源码版权声明原样保留。
