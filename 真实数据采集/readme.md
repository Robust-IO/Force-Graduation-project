# 真实数据采集

## 先录一段 10 秒数据

先关掉键盘控制和占用相机或串口的程序。**若看板正在直读，先点“切换到采集旁路”，等设备释放，或关闭看板。** 三台相机约需 553 MB 空间。确认画面可以录制后运行：

```bash
cd ~/桌面/毕业设计/真实数据采集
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

自 2026-12-29 起，同一状态包额外保留 `wrench_reference`（控制器参考坐标系下的六维力和力矩），旧文件没有这个字段。实测 V3.9.3 原始包中 Ty 和 Tz 连续逐字节相同，**未经独立加载验证，不把 raw Tz 当成独立通道**。参考值受坐标系和负载配置影响，不能把参考值的最后一个分量直接拼到原始值中。详见[实机只读诊断](../仿真搭建与数据生成/04_力传感器标定/README.md)。

元数据 `streams.robot.raw_ty_tz_repeated` 在 Ty 确实变化、有效帧至少两帧时，记录所有有效帧的 Ty 和 Tz 是否相等。静止常量或样本不足时为 null。通道独立性 `raw_tz_independence` 保持 unverified，参考坐标配置标为未知。即使 `invalid=0`，也应另查这些质量信息。

检查最近一次结果并播放第一台相机。播放使用固定 30 FPS，分析时以逐帧时间戳为准。

```bash
run=$(find recordings -mindepth 1 -maxdepth 1 -type d | sort | tail -1)
cat "$run/manifest.json"
head -n 1 "$run/robot.jsonl" "$run/gripper.jsonl" "$run/camera_0.jsonl"
ffplay -f rawvideo -pixel_format yuyv422 -video_size 640x480 -framerate 30 "$run/camera_0.yuy2"
```

初步验收时，检查 5 条流都非空、无报错、无无效状态。10 秒通常有约 1000 个 FR5 包和每台约 300 帧彩色图。每个图像文件的大小应等于该流帧数乘以 614400。不能用这些数量单独证明没有丢帧。
