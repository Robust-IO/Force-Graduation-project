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

## 顶层入口

| 命令 | 用途 |
|---|---|
| `pixi run dashboard` | 直读关节、原始六维力、夹爪开度和三路彩色预览，显示频率及异常。见 [看板说明](internal/docs/看板使用.md)。 |
| `pixi run dashboard --passive` | 只检查采集心跳。3 秒预警、6 秒超时。 |
| `pixi run check` | 独立检查 FR5、力传感器、深度帧及 IMU。临时编译内部的 depth.c。 |
| `pixi run init-gripper` | 输入 INIT 后可能触发夹爪全行程寻位。先清空夹持区，避免夹手或释放工件。 |
| `pixi run keyboard --backend servo` | 键盘预演。省略 --backend 时默认 JOG。只有显式加 --live 才控制实机，先读 [键盘控制说明](internal/docs/键盘控制.md)。 |
| `pixi run record` | 独立采集 10 秒观测，支持旁路看板。 |

键盘 W/S 对应 −X/+X，A/D 对应 −Y/+Y，Q/E 对应 +Z/−Z，J/K 闭合或张开夹爪。Servo 支持多轴速度合成，L 切换 25 和 5 mm/s，默认高速。松键减速，空格请求停止，Esc 退出。长按无累计行程上限，需确保运动范围净空、实体急停可用。软件没有环境避障功能。

## 硬件与验证进度

- 法奥 FR5 V6.0，控制器 V3.9.3，IP 为 `192.168.58.2`。20004 反馈、20003 XML-RPC。实测双连接时只有第一条收到反馈，直读看板会在本机给键盘程序转发状态。直接采集前应释放直读连接。
- 钧舵 EPG40-050，FTDI 序列号 `D30JJBJZ`，115200 8N1，Modbus 站号 9。位置码 0 全开、255 全闭，毫米值按标称 40 mm 换算，待实际标定。曾出现 FTDI USB 通信故障，串口存在不代表夹爪读数有效。
- 相机以序列号绑定。camera_0 为 D435i / 261443062945，camera_1 为 D435i / 261143060065，camera_2 为 D405 / 255323074186。三台已验证同时读取彩色流约 30 Hz。
- 已完成 JOG 单步、ServoCart 绝对目标跟踪和控制周期统计。早期单轴 Z 实机测试约 125 Hz，原始测试记录 `internal/docs/FR5_Z轴跟踪测试_20261224.csv` 仅保存在本地。多轴组合、速度切换和新采集原型有离线测试，实机效果以对应版本的实际采集记录为准。

## 内部文件与测试

`internal/` 存放 FR5 协议、串口、相机、心跳、反馈转发、控制和计时模块。`internal/docs/` 存放详细说明与历史记录，`internal/tests/` 存放模拟测试。Pixi 环境提供 Python 3.12、PyGObject、GTK 3、GStreamer、pyserial、GCC 和 Linux V4L2 头文件。回归测试使用本地模拟器和 GTK 窗口，需图形桌面，不驱动真实设备。

```bash
pixi run test
```
