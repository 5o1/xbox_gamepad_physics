# Linux 虚拟系统手柄输出层（2026-11-19）

## 结论

- **已完成：** `src/xbox_gamepad_physics/vdev/` 把 `GamepadState` 校验、量化、打包为 Xbox 360 兼容报告，并通过 Linux uinput 发送。设备层不做阈值、死区或平滑；数字通道必须已经是 0/1（v2 语义），否则抛出 `StateValidationError`，从不二值化。
- **软件回归：** fast 回归全部通过（unittest 383 个运行、346 通过、37 跳过；MuJoCo pytest 30 通过；Node 35/35），见“回归结果”。设备层的单元测试使用假 evdev，验证映射、量化、限速和边沿保留、力反馈记录与拆除顺序。
- **真机 uinput 集成测试尚未运行：** 共享采集站节点上 `/dev/uinput` 为 `root:root 0600`，普通用户无读写权限。按所有者决定（“你用 sudo 跑一条命令(推荐)”），节点上已准备好隔离环境和 `run_check.sh`，需所有者亲自执行一次 `sudo bash ~/xgp_vdev_check_20261119/run_check.sh`。截至 2026-11-21 尚未执行，因此每个按键/轴的期望值与实际值、X/Y 不互换、设备拆除，都还没有在内核上得到证实。
- **未验证：** Windows（本阶段不做）；v2 落地后与实时仿真器的端到端联调（当前控制器按键仍输出连续值，设备层会按设计拒绝）；SDL/Steam/Proton 的实际识别；端到端延迟；控制器 Y 轴符号（H-C1）。

## uinput 权限要求（准确表述）

集成测试需要以下任一条件，本项目不修改系统配置：

1. 所有者以 root 运行一次检查（已准备，推荐）：`sudo bash ~/xgp_vdev_check_20261119/run_check.sh`。进程退出即销毁设备，不留下系统改动。
2. 或由主机管理员让测试用户对 `/dev/uinput` 拥有读写权限（例如 udev 规则加组，示例见 `docs/virtual_device.md`，未应用）。

节点上的现状（普通用户检查，2026-11-20 09:22 CST）：

```text
/dev/uinput: crw------- root root (mode 0o600, uid 0, gid 0)
effective uid/gid 1000/1000; read=false, write=false
check | channel | evdev code name | expected | actual | PASS/FAIL
uinput prerequisite | - | - | available prerequisite | /dev/uinput is not readable and writable for this user | SKIP
Summary: 0 PASS, 0 FAIL, 1 SKIP
```

这一步证明节点上的复制源码和 Python 3.10.12 环境能干净导入（evdev 1.9.3、PySDL2 0.9.17、pysdl2-dll 2.32.10，SDL2 2.32.10 可加载），不证明设备创建或回读。

## 采集站空闲检查

规则：测试前确认没有采集或遥操作会话。进程命令行匹配（不区分大小写）
`collection_server|teleop|camera_service|realsense2_camera|ros2 (launch|run)|candump|--mode shadow|dexstation_<node>|s0_run` 即视为繁忙。

- 2026-11-19 21:58 CST：繁忙（一个刚启动的 `collection_server.py --task xbox_gamepad_v3_4` 会话，负载约 7），停止。
- 之后两轮各 6 小时的只读轮询（每 10 分钟）均只看到同一个 `collection_server.py`（PID 1846541），负载约 0.1。
- 所有者决定（2026-11-20）：只把这一个空闲的 `collection_server.py`（PID 1846541）视为非活动，按 PID 排除；长期存在的 `tmux new -s teleop` 服务器按“以 tmux 开头”排除。其他模式仍然阻止测试；`run_check.sh` 在创建设备前会再查一次，繁忙则以退出码 3 结束。
- 2026-11-20 09:24 CST 复查（已脱敏）：

```text
Fri Nov 20 09:24:44 CST 2026
 09:24:44 up 5 days, 17:11,  6 users,  load average: 0.10, 0.12, 0.09
GPU compute processes: none
blocking matches: none
excluded (owner decision):
  87115 <user>   5-09:20:14 tmux new -s teleop
1846541 <user>     09:53:28 ~/<env>/bin/python scripts/collection_server.py --workbench ar5_08_g20_bench_bimanual --task xbox_gamepad_v3_4 ...
IDLE
```

## 设计要点

| 项 | 取值 |
|---|---|
| 设备身份 | `Xbox 360 Compatible Virtual Gamepad (xbox_gamepad_physics)`，USB 045e:028e，version 0x0110 |
| 按键 | south→BTN_SOUTH，east→BTN_EAST，west→BTN_X(0x133)，north→BTN_Y(0x134)，TL/TR，SELECT/START/MODE，THUMBL/THUMBR |
| 摇杆 | ABS_X/Y/RX/RY，−32768..32767，Y 向下为正（直接透传） |
| 扳机 | ABS_Z/RZ，0..255 |
| 十字键 | HAT0X = 右 − 左，HAT0Y = 下 − 上；相反方向同时按下记为 0 并计入 `dpad_conflicts` |
| 量化 | 摇杆 x≥0 取 round(32767x)，否则 round(32768x)；扳机 round(255t)；四舍六入五取偶 |
| 速率 | 最高 250 Hz（4 ms），边沿保留队列：只合并不会撤销边沿的尾部状态，排队超过 64 抛 `EdgeQueueOverflow` |
| 力反馈 | FF_RUMBLE，16 个槽；上传/擦除被确认并记录（`feedback_log` 与 logger `xbox_gamepad_physics.vdev`），不驱动任何物理设备 |
| Pair | 不上报 |

python-evdev 1.9.3 的 `begin_upload`/`begin_erase` 把请求号写到不存在的属性上，导致 `request_id` 恒为 0；本项目在 `linux_uinput.py` 的子类中修正，并关闭会打开无关 `/dev/input/event*` 节点的发现回退。

集成检查（`python -m tests.acceptance.linux_uinput.check --json OUT`）逐行输出 `check | channel | evdev code name | expected | actual | PASS/FAIL`，覆盖身份、能力位、ABS 配置、每个按键单独按下/释放、X/Y 显式核对、各轴取值与隔离、双扳机同时、9 种十字键组合、边沿保留（间隔 ≥3.8 ms）、力反馈、隔离命名空间内的 SDL 回读，以及设备拆除。SDL 回读只在私有挂载命名空间中进行，其 `/dev/input` 仅含本设备节点；无法隔离时跳过，绝不扫描主机设备。

## 回归结果

最终工作树（本提交内容），`PYTHONPATH=src`，Python 3.12，Node v22：

- unittest：Ran 383，OK，skipped=37，即 346 通过。
- 跳过原因：
  - 26：Historical checkout archive is not present（FrozenAcceptanceTest 子测试）
  - 3：Optional torch is not installed；1：Torch is an optional training dependency
  - 2：requires private a1 resource copy；1：requires private resource copy
  - 1：SAPIEN is not installed；1：SAPIEN is an optional backend dependency
  - 1：Historical resource tree is retained for provenance only.
  - 1：`test_owned_uinput_device`：python-evdev 不可用，且 `/dev/uinput` 对当前用户不可读写
- MuJoCo pytest：30 passed。
- Node：35/35 passed。

## 后续

1. 所有者在采集站空闲时执行 `sudo bash ~/xgp_vdev_check_20261119/run_check.sh`；之后取回 `result_root.json`/`result_root.log`，逐行核对，并删除节点上的 `~/xgp_vdev_check_20261119`（普通用户即可删除）。
2. 按键阈值模型 v2 落地后，用实时仿真器输出做端到端联调。
3. 在 Steam/Proton 与 SDL 游戏中确认识别与映射，并测量延迟。
