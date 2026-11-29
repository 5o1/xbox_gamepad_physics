# Linux 虚拟系统手柄输出层

`xbox_gamepad_physics.vdev` 把 `GamepadState` 作为一个 Xbox 360 兼容的虚拟手柄
提交给 Linux 输入子系统（uinput/evdev），让读取系统手柄的程序（SDL、Wine 等）
看到本项目的仿真手柄。它只做软件输入，不读取、不抓取、不转发任何实体输入设备，
不向实物或机器人发送任何命令；力反馈只接收和记录。Windows 后端暂不提供。

## 分层与语义

```text
GamepadSignalController 默认配置（唯一上游，保留现有死区）
    ↓ GamepadState
vdev.pack_state：校验 → 量化 → 打包（不做阈值、死区、平滑）
    ↓ Xbox360Report
vdev.VirtualGamepadOutput：墙钟 250 Hz 上限，按键边沿不丢
    ↓
vdev.linux_uinput.UinputXbox360Sink：uinput 设备；FF_RUMBLE 只记录
```

**输入要求（sdl3-gamepad-core-v2 语义）**：数字按键必须恰好是 0 或 1，轴为连续值。
设备层遇到非 0/1 的数字值会抛出 `StateValidationError`，**绝不在这里二值化**。
v2 已落地：`GamepadSignalController` 对每个数字键（含 D-pad 每个方向）按触点闭合输出 0/1，
可以直接送进设备层。设备层不按 `layout_id` 拦截，只校验数值。

## 设备身份与映射

身份：bustype USB（0x03）、VID 0x045e、PID 0x028e、version 0x0110，名称
`Xbox 360 Compatible Virtual Gamepad (xbox_gamepad_physics)`。这是为兼容既有 Xbox 消费路径
选择的输出身份，不表示机械模型改变，也不声称拥有 Microsoft 的 VID。

| 通道 | evdev | 范围/取值 |
| --- | --- | --- |
| south (A) / east (B) | BTN_SOUTH 0x130 / BTN_EAST 0x131 | 0/1 |
| west (X) / north (Y) | BTN_X 0x133 / BTN_Y 0x134（历史别名，不用 BTN_WEST/BTN_NORTH） | 0/1 |
| left/right_shoulder (LB/RB) | BTN_TL / BTN_TR | 0/1 |
| back / start / guide (View/Menu/Xbox) | BTN_SELECT / BTN_START / BTN_MODE | 0/1 |
| left/right_stick (L3/R3) | BTN_THUMBL / BTN_THUMBR | 0/1 |
| left_x, left_y | ABS_X, ABS_Y | −32768…32767，Y 向下为正 |
| right_x, right_y | ABS_RX, ABS_RY | −32768…32767，Y 向下为正 |
| left/right_trigger | ABS_Z / ABS_RZ | 0…255 |
| dpad_* | ABS_HAT0X = 右−左，ABS_HAT0Y = 下−上 | −1…1 |

所有轴 fuzz = flat = resolution = 0，不在设备层加死区或平滑。Pair 不上报。

Guide 的交付：设备始终把 guide 作为 BTN_MODE 发送，与其他按键相同，不改成键盘键。
各消费者能否看到它（SDL、Steam、Proton 等可能被系统或 Steam 接管）在实测后逐个记录：

| 消费者 | 结果 | 依据 |
|---|---|---|
| Linux evdev（内核） | 可见，BTN_MODE | 2026-11-30 真机集成测试 |
| SDL 2.32.10（evdev 路径，隔离命名空间，无 Steam） | 可见，SDL_CONTROLLER_BUTTON_GUIDE | 2026-11-30 真机集成测试 |
| Steam、Proton、真实游戏 | 未测 | — |
负责人 2026-11-29 选择这一方案（调研列出的选项 (a)），原话：“2. a”。
Windows 上公开的 XInputGetState 和 Windows.Gaming.Input 标准 gamepad 都没有 Guide 通道；
Windows 后端尚未实现，届时另议。
Y 方向：规范通道沿用 SDL 语义（Y 向下为正），与 evdev 一致，直接透传；
控制器的机械符号是否与该约定一致，属于尚未验证的独立问题（调研 H-C1）。

同轴两个相反方向同时为 1 时，该 hat 轴输出 0，并在 `Xbox360Report.dpad_conflicts` 和
`stats["dpad_conflicts"]` 中计数，不采用“后按者优先”。可用掩码之外的通道按中立输出；
Xbox 360 布局没有位置的通道（misc、背键、触摸板）若非零则拒绝。`task_mask` 不影响输出。

## 量化

令 `R` 为就近取整、恰好半整数时取偶数（Python `round`）：

- 摇杆：`x ≥ 0` 时 `R(32767·x)`，否则 `R(32768·x)`；−1→−32768，0→0，1→32767，±0.5→±16384；
- 扳机：`R(255·t)`，0.5→128；
- 数字按键：直接写 0/1。

## 频率与边沿

`VirtualGamepadOutput` 按墙钟（`time.monotonic_ns`）限制为每 4 ms 最多一帧（250 Hz，
对应 1708 USB 输入端点 4 ms 间隔的一份枚举记录；这是工程上限，不是测得的上报率或延迟承诺）。
只发送有变化的帧；模拟量只保留最新值；按键和 D-pad 的每次按下/释放都按顺序保留，
即使在 4 ms 内先按后放也会分两帧发出。待发队列超过 `max_pending`（默认 64）时抛出
`EdgeQueueOverflow`，不静默丢弃。没有后台发送线程：调用方需持续调用 `submit()` 或
`pump()`，停止前调用 `close()`（先排空队列，再发中立帧，最后销毁设备）。

## 力反馈

设备声明 `EV_FF`/`FF_RUMBLE`（16 个效果槽）。后台线程及时应答上传与删除请求，
并把上传、删除、播放、停止、增益记录到 `feedback_log` 和
`logging.getLogger("xbox_gamepad_physics.vdev")`。FF_RUMBLE 的强/弱两路幅值不能表示
One S 的扳机马达；反馈不会转发给任何设备、仿真或电机。单个请求应答失败（例如请求方已超时）
记为 `error` 并继续服务后续请求；只有读取 uinput 句柄失败才停止后台线程。

内核在应答前会阻塞请求方最多 30 秒，应答线程需要拿到 Python GIL 才能运行。python-evdev 的
`upload_effect`/`erase_effect` 在 ioctl 期间不释放 GIL，所以不能在创建设备的同一 Python 进程里
用它们上传效果：那样应答线程无法运行，请求会在 30 秒后超时。游戏等消费者本来就在别的进程，
验收检查也改为在子进程里发出力反馈请求。

## 安装与权限

```sh
python -m pip install "./xbox_gamepad_physics-<version>-py3-none-any.whl[vdev]"
```

`vdev` extra 只在 Linux 上安装 python-evdev（BSD 许可，与本项目 MIT 兼容）。

需要两类权限，本项目代码从不修改系统权限：

1. 创建端：运行进程对 `/dev/uinput` 有读写权限；
2. 消费端：读取虚拟手柄的程序对新建的 `/dev/input/eventN` 有读权限（收发力反馈还需写权限）。

许多发行版默认 `/dev/uinput` 为 `root:root 0600`，`/dev/input/event*` 为 `root:input 0660`。
以下 udev 规则是**部署示例**，须由主机管理员决定是否采用，本项目不会自动写入：

```udev
# 桌面登录会话：给当前座席用户 ACL（规则需在发行版 uaccess 处理之前生效，例如 70-*.rules）
SUBSYSTEM=="misc", KERNEL=="uinput", TAG+="uaccess", OPTIONS+="static_node=uinput"

# 无交互服务：管理员创建专用组（组名仅为示例）
SUBSYSTEM=="misc", KERNEL=="uinput", GROUP="virtual-gamepad", MODE="0660"

# 让消费端只读到本虚拟设备，而不是开放全部输入设备
SUBSYSTEM=="input", KERNEL=="event*", ATTRS{name}=="Xbox 360 Compatible Virtual Gamepad (xbox_gamepad_physics)", TAG+="uaccess"
```

把用户加入 `input` 组会同时获得读取键盘、鼠标等所有输入设备的权限，不推荐。
配置完成后，设备层进程不应长期以 root 运行。

## 使用

```python
from xbox_gamepad_physics.state import GamepadState
from xbox_gamepad_physics.vdev import VirtualGamepadOutput
from xbox_gamepad_physics.vdev.linux_uinput import UinputXbox360Sink

with VirtualGamepadOutput(UinputXbox360Sink()) as pad:
    pad.submit(GamepadState.xbox_one_s({"south": 1.0, "left_x": 0.5}))
    pad.submit(GamepadState.xbox_one_s())
    pad.flush()
```

无设备权限时可先运行 `python examples/virtual_gamepad_demo.py --dry-run` 查看报告序列。

## 验证范围

- 快速回归（`tests/test_vdev_*.py`）验证校验、量化、打包、限频和边沿保留，以及用伪 evdev 模块
  检查 uinput 后端的能力声明、写入顺序、关闭流程和反馈应答；不创建真实设备。
- 集成检查 `python -m tests.acceptance.linux_uinput.check --json <输出>` 在有 uinput 权限的
  原生 Linux 主机上创建设备，用 evdev（以及可用时的 SDL）读回每个按键和轴，最后确认设备已销毁；
  无权限时以明确原因跳过。结果见 `docs/reports/2026-11-19-virtual-device/README.md`。
- 尚未验证：Windows 后端（未实现）；v2 落地后与实时仿真器的端到端联调；Steam/Proton/真实游戏识别；
  端到端延迟。
