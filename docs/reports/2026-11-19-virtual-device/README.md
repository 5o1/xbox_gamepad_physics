# Linux 虚拟系统手柄输出层（2026-11-19）

## 结论

- **已完成：** `src/xbox_gamepad_physics/vdev/` 把 `GamepadState` 校验、量化、打包为 Xbox 360 兼容报告，并通过 Linux uinput 发送。设备层不做阈值、死区或平滑；数字通道必须已经是 0/1（契约 v2），否则抛出 `StateValidationError`，从不二值化。
- **真机内核集成测试通过（2026-11-30）：** 所有者在共享采集站上用 sudo 以 root 运行检查（`/dev/uinput` 为 `root:root 0600`）。第三次运行 188 PASS、0 FAIL、0 SKIP，代码为分支 `fix/uinput-ff-check` 的 087fbfa。覆盖内核身份与能力位、每个按键单独按下/释放、X/Y 不互换、各轴取值与隔离、9 种十字键组合、边沿保留与时序、力反馈完整生命周期、隔离命名空间内的 SDL 2.32.10 回读，以及设备拆除。拆除后没有残留设备、进程或 root 文件。
- **测试中发现并修复：** 同一 Python 进程内用 python-evdev 上传力反馈会因 GIL 卡住应答线程直到内核 30 秒超时；检查改为由子进程发出力反馈请求（与游戏一致）。设备层改为报告真实 errno，单个请求失败后继续服务。检查里两处期望改为符合内核与 SDL 的实际行为（擦除前内核先停止效果；SDL 用自带名称 “Xbox 360 Controller” 命名 045e:028e）。
- **未验证：** Windows（本阶段不做）；与实时仿真器的端到端联调；Steam/Proton 与真实游戏的识别；端到端延迟；控制器 Y 轴符号（H-C1）。

## 真机内核集成测试（2026-11-30）

所有者在共享采集站上执行 `sudo bash ~/xgp_vdev_check_20261119/run_check.sh`。节点目录里的 24 个源文件与 `source_manifest.json` 记录的提交逐一核对一致。所有者决定去掉运行前的空闲门禁（原话：“不要加门禁了”），脚本只记录时间。

| 运行 | 代码 | 结果 | 说明 |
|---|---|---|---|
| 1 | 5c95edc | 83 PASS、1 FAIL | 力反馈上传卡住 30 秒后超时：检查在设备所在的同一进程里调用 python-evdev `upload_effect`，其 C 实现在 ioctl 期间不释放 GIL，应答线程无法运行；超时后应答线程的 `begin_upload` 因请求已释放而失败，旧代码把 ioctl 的 -1 误报为 errno 1，并让应答线程永久退出。SDL 回读排在力反馈之后，没有执行。 |
| 2 | c237d71 | 87 PASS、2 FAIL | 力反馈改由子进程发出后完整通过（上传、播放、停止、擦除的字段全部正确）。两处失败都是检查的期望错误：擦除前内核先停止效果（ff-core `erase_effect` 先调用 `playback(id, 0)`），所以显式停止后再擦除会记录两次停止；SDL 对 045e:028e 使用自带名称，按名称比对的身份检查因此拒绝读取。 |
| 3 | 087fbfa | **188 PASS、0 FAIL、0 SKIP** | 全部通过。 |

第三次运行的要点（root，uid 0；设备节点 `/dev/input/event22`）：

- 内核身份：名称 `Xbox 360 Compatible Virtual Gamepad (xbox_gamepad_physics)`，bustype 3（USB），vendor 1118（0x045e），product 654（0x028e），version 272（0x0110）。
- 能力位：事件类型 [0, 1, 3, 21]；11 个按键码；8 个轴；FF_RUMBLE；16 个效果槽。ABS 配置 8 行全部符合。
- 按键：11 个按键各自单独按下/释放；X 为 BTN_X 0x133（307），Y 为 BTN_Y 0x134（308），不互换。
- 轴与十字键：26 行轴取值与隔离、双扳机同时（LT=0.5→128，RT=1→255）、9 种十字键组合全部通过。
- 边沿：4 ms 内先按后放的两个边沿都送达，内核时间戳间隔 4.056 ms（要求 ≥3.8 ms）；连续提交耗时 0.071 ms。
- 力反馈：生命周期 upload、play、stop、stop、erase；字段 effect 0、strong 12345、weak 23456、250 ms、延迟 10 ms 全部一致。
- SDL（2.32.10，PySDL2 0.9.17）：在私有挂载命名空间中运行，`/dev/input` 只有 `event22`；SDL 枚举到唯一一个手柄，vendor/product 045e:028e、路径 `/dev/input/event22`；SDL 自带名称 “Xbox 360 Controller”；`SDL_IsGameController` 为真，使用 SDL 内置的 X360 Controller 映射（GUID 030016045e0400008e02000010010000）。通过 SDL 读到的 48 行按键（含 X、Y 不互换，Guide 可见）与 48 行轴全部符合。
- 拆除：事件节点与 sysfs 名称都已消失；没有残留检查进程；目录里没有 root 拥有的文件。

## uinput 权限要求（准确表述）

集成测试需要以下任一条件，本项目不修改系统配置：

1. 所有者以 root 运行一次检查（本次采用）：进程退出即销毁设备，不留下系统改动。
2. 或由主机管理员让测试用户对 `/dev/uinput` 拥有读写权限（例如 udev 规则加组，示例见 `docs/virtual_device.md`，未应用）。

## 采集站空闲检查（历史，2026-11-30 起取消）

所有者 2026-11-30 决定不再设空闲门禁（“不要加门禁了”）：采集服务多次重启，按 PID 排除反复失效。以下为此前的记录。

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

1. 与实时仿真器输出做端到端联调。
2. 在 Steam/Proton 与 SDL 游戏中确认识别与映射（包括 Guide 是否被系统或 Steam 接管），并测量延迟。
3. 控制器 Y 轴机械符号核对（H-C1）。
