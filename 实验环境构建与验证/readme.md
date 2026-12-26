# 毕业设计 · 实验环境构建与验证

研究目标是评估六维力反馈能否改善 USB、Type-C 等精密插接任务的成功率、耗时和失败恢复能力。当前已经搭好硬件读数、键盘遥操作和状态监控，下一步是验证 10 秒原始观测采集。研究构思另存于本地的 `毕业设计构思.md`。

## Pixi 项目环境

在项目根目录（`毕业设计/`）运行以下命令。首次部署用 `pixi install --locked` 根据 [pixi.lock](../pixi.lock) 安装环境。所有任务都在 `实验环境构建与验证/` 下执行，也可以从该子目录直接调用。

```bash
cd ~/桌面/毕业设计
pixi install --locked
pixi run test
```

依赖和任务统一在 [pixi.toml](../pixi.toml) 管理。新增依赖用 `pixi add 包名`，也可以编辑清单后运行 `pixi install`，将清单与锁文件一起保存。若要直接运行脚本，先在项目根目录运行 `pixi shell`，再进入实验目录。图形界面仍需系统提供显示服务，设备访问权限由宿主机管理。

## 先录一段 10 秒数据

先关掉键盘控制、硬件检查和占用相机或串口的程序。**若看板正在直读，先点“切换到采集旁路”，等设备释放，或关闭看板。** 三台相机约需 553 MB 空间。确认画面可以录制后运行：

```bash
cd ~/桌面/毕业设计/实验环境构建与验证
pixi run record
```

程序不发送运动、使能或清零命令。等待各路首个样本或启动失败后开始 10 秒计时，结束后打印目录、条数、实测频率和无效状态数。一条流出错时保留其他流，错误或无效状态会导致非零退出码。每次新建 `recordings/年月日_时分秒_微秒/`。没有 `manifest.json` 的目录应视为未完成。

可以另开终端运行 `pixi run dashboard --passive` 观察采集心跳。采集时不要切回直读。当前原型只验证观测链路，独占串口和相机，不同时进行键盘遥操作，不记录动作、深度或 IMU。

## 数据怎么读

每路各自采样，既不重采样，也不按行号拼接。每个 JSONL 文件每行一个样本。所有 `timestamp` 均为主机接收样本时的单调时钟纳秒值，减去 `manifest.json` 中的 `start_monotonic_ns` 再除以 1e9 即相对秒数。主机接收时间会包含通信和缓冲延迟，尚未做硬件同步。

| 文件 | 每条观测与采样方式 |
|---|---|
| `robot.jsonl` | `timestamp`、`joint_positions`（六轴角度，°）、`tcp_pose`（XYZ mm、RxRyRz °）、`wrench_raw`（Fx/Fy/Fz、Tx/Ty/Tz）、`ft_active`、帧计数 `frame`、控制器时间 `controller_time`（年、月、日、时、分、秒、毫秒）。同一 FR5 状态包共享时间戳，逐包记录，之前约 100 Hz。力为原始值，未校零或做重力补偿。未激活时原样保留并标记无效。 |
| `gripper.jsonl` | `timestamp`、`gripper_state`。每次 Modbus 查询响应单独记时，保留 `position`、`status`、`fault` 及估计总开度 `opening_mm`。未就绪时开度为 null。夹爪按请求应答，轮询速率取决于串口，并非内部传感器更新频率。 |
| `camera_0.jsonl` 至 `camera_2.jsonl` | 每台独立取帧，记录 `timestamp`、GStreamer 的 `pts_ns`、`sequence` 和同名字段（如 `camera_0`）中的零基帧号。PTS 属于各自管线，不直接跨相机对齐。 |
| `camera_0.yuy2` 至 `camera_2.yuy2` | 实际彩色像素。各自按 640×480、30 FPS 配置 YUY2，原样连续写入。第 i 帧的文件偏移为 i × 614400 字节。 |
| `manifest.json` | 时间基准、采集窗口、相机序列号、帧格式和各流的 `count`、`hz`、`invalid`、`error`。频率按首尾样本间隔计算。 |

检查最近一次结果并播放第一台相机。播放使用固定 30 FPS，分析时以逐帧时间戳为准。

```bash
run=$(find recordings -mindepth 1 -maxdepth 1 -type d | sort | tail -1)
cat "$run/manifest.json"
head -n 1 "$run/robot.jsonl" "$run/gripper.jsonl" "$run/camera_0.jsonl"
ffplay -f rawvideo -pixel_format yuyv422 -video_size 640x480 -framerate 30 "$run/camera_0.yuy2"
```

初步验收时，检查 5 条流都非空、无报错、无无效状态。10 秒通常有约 1000 个 FR5 包和每台约 300 帧彩色图。每个图像文件的大小应等于该流帧数乘以 614400。不能用这些数量单独证明没有丢帧。

## 重新设置实验起点

在 `实验环境构建与验证/` 下运行。先退出其他控制端，将机械臂调到希望保存的位置，确认手动模式、已使能、静止、力反馈正常，工具号与工件号均为 0。核实腕部、支架、夹爪和线缆在整个旋转路径上有净空，确保现场可随时急停。固定法兰中心时，指尖仍会沿弧线移动。

```bash
pixi run python set_start_pose.py         # 只读检查并打印目标
pixi run python set_start_pose.py --live  # 重新读取当前 XYZ，通过预检后保存并调整姿态
```

程序将当前控制器 TCP 的 XYZ 与固定角度 (180°, 0°, 142°) 组合，逐段检查连续逆解、软限位及正解。预检失败不改起点。通过后将旧文件备份至 `internal/start_pose.previous.json`（只保留上一版），再将新 TCP 和对应关节解写入 `internal/start_pose.json`，最后复用 reset 的 ServoJ 关节伺服和到位检查。若动作失败或中断，新起点仍保留。已在容差内时仅更新文件。此操作不控制夹爪。预检不包含环境碰撞检测。

## 自动复位

在 `实验环境构建与验证/` 目录运行 `pixi run python reset.py` 只读预检。按工具 0 法兰中心保存 [当前起点](internal/start_pose.json)，XYZ 单位 mm，角度单位 °。基坐标姿态取 (180, 0, 142)，法兰轴线朝 −Z。偏航按右侧桌边目视估计，待确认。调整前后的现场图片及原始位姿仅保存在本地。

**只有加 `--live` 才会真实运动，停稳后夹爪将全开，可能释放工件。** 先退出其他控制程序，确认机械臂手动、已使能、静止且无故障，工具和工件号为 0，空载、无接触，夹爪已使能。检查整个运动路径、支架、线缆和夹爪全开空间，确保人员远离并可随时使用实体急停。若仍处于插接状态，应先退出接触。程序不做避障、先抬升或自动拔出。

```bash
cd ~/桌面/毕业设计/实验环境构建与验证
pixi run python reset.py         # 仅检查机械臂，不操作夹爪
pixi run python reset.py --live  # 确认路径和全开空间安全后单独执行
```

- 起始距离、姿态和各关节与目标的差值不设固定门槛。笛卡尔直线插补、逐周期求解关节目标并以 ServoJ 复位，平移上限 25 mm/s，姿态变化上限 5°/s，采用三次平滑插补，平移与姿态同步完成。小行程、加减速及同时旋转时实际速度可能更低。
- 继续预检控制器版本、参考逆解连续性、软限位、正解和目标关节构型。Rz 采用最短角差插补，逆解时才将 Rz 归一化，可跨越 ±180°。Rx/Ry 跨界、无连续逆解或接近关节限位时拒绝执行。各关节每周期目标变化限制为 0.16°，规划可能相应延长复位时间。运行中检查安全状态、力变化和反馈延迟。跟踪保护只按近期同向进展计算余量，平移最多增加 2.5 mm，姿态最多增加 0.5°。力阈值未放宽，大角度变化引起的重力变化也可能触发中止。
- 机械臂到位并停稳后再次检查 TCP，夹爪自动请求位置码 0（标称 40 mm）。已经在起点也会检查并全开。未使能时不自动寻位，请按需单独执行 `pixi run init-gripper`。故障、接触或超时不判定为全开。Ctrl+C 仅请求停止，不能替代实体急停。

## 顶层入口

| 命令 | 用途 |
|---|---|
| `pixi run dashboard` | 直读关节、原始六维力、夹爪开度和三路彩色预览，显示频率及异常。见 [看板说明](internal/docs/看板使用.md)。 |
| `pixi run dashboard --passive` | 只检查采集心跳。3 秒预警、6 秒超时。 |
| `pixi run check` | 独立检查 FR5、力传感器、深度帧及 IMU。临时编译内部的 depth.c。 |
| `pixi run init-gripper` | 输入 INIT 后可能触发夹爪全行程寻位。先清空夹持区，避免夹手或释放工件。 |
| `pixi run keyboard` | 键盘预演。省略 --backend 时默认 ServoJ 低速档。只有显式加 --live 才控制实机，先读 [键盘控制说明](internal/docs/键盘控制.md)。 |
| `pixi run keyboard --backend servoj` | 关节伺服预演。显式选择默认后端，实验角以起始 Rz 为零，目标范围 ±90°，实机仅验证过低速 Z 轴短行程。详见 [ServoJ 说明](internal/docs/键盘控制.md)。 |
| `pixi run python set_start_pose.py`（在实验目录下） | 预检新起点。加 `--live` 后保存并调整姿态，保持夹爪状态。 |
| `pixi run python reset.py`（在实验目录下） | 只读预检。加 `--live` 后自动复位并全开夹爪。 |
| `pixi run record` | 独立采集 10 秒观测，支持旁路看板。 |

键盘 W/S 对应 −X/+X，A/D 对应 −Y/+Y，Q/E 对应 +Z/−Z，J/K 闭合或张开夹爪。Servo 支持多轴速度合成，Z / C 控制 Rz 增大或减小（5°/s），可与平移同时使用。L 仅切换平移速度 25 和 5 mm/s，默认 ServoJ 低速，可用 `--backend servo` 显式选择 ServoCart 高速。松键减速，空格请求停止，Esc 退出。长按无累计行程上限，需确保运动范围净空、实体急停可用。软件没有环境避障功能。

## 硬件与验证进度

- 法奥 FR5 V6.0，控制器 V3.9.3，IP 为 `192.168.58.2`。20004 反馈、20003 XML-RPC。实测双连接时只有第一条收到反馈，直读看板会在本机给键盘程序转发状态。直接采集前应释放直读连接。
- 钧舵 EPG40-050，FTDI 序列号 `D30JJBJZ`，115200 8N1，Modbus 站号 9。位置码 0 全开、255 全闭，毫米值按标称 40 mm 换算，待实际标定。曾出现 FTDI USB 通信故障，串口存在不代表夹爪读数有效。
- 相机以序列号绑定。camera_0 为 D435i / 261443062945，camera_1 为 D435i / 261143060065，camera_2 为 D405 / 255323074186。三台已验证同时读取彩色流约 30 Hz。
- 已完成 ServoJ 与 ServoCart 运动控制和周期统计。早期单轴 Z 实机测试约 125 Hz，原始测试记录 `internal/docs/FR5_Z轴跟踪测试_20261224.csv` 仅保存在本地。多轴组合、速度切换和新采集原型有离线测试，实机效果以对应版本的实际采集记录为准。

## 内部文件与测试

`internal/` 存放 FR5 协议、串口、相机、心跳、反馈转发、控制和计时模块。`internal/docs/` 存放详细说明与历史记录，`internal/tests/` 存放模拟测试。Pixi 环境提供 Python 3.12、PyGObject、GTK 3、GStreamer、pyserial、GCC 和 Linux V4L2 头文件。回归测试使用本地模拟器和 GTK 窗口，需图形桌面，不驱动真实设备。

```bash
pixi run test
```
