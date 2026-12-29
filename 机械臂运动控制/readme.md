# 毕业设计 · 机械臂运动控制

研究目标是评估六维力反馈能否改善 USB、Type-C 等精密插接任务的成功率、耗时和失败恢复能力。当前已经搭好硬件读数、键盘遥操作和状态监控，下一步是验证 10 秒原始观测采集。研究构思另存于本地的 `毕业设计构思.md`。

## Pixi 项目环境

在项目根目录（`毕业设计/`）运行以下命令。首次部署用 `pixi install --locked` 根据 [pixi.lock](../pixi.lock) 安装环境。控制任务使用 `机械臂运动控制/`，录制任务使用 `真实数据采集/`。

```bash
cd ~/桌面/毕业设计
pixi install --locked
pixi run test
```

依赖和任务统一在 [pixi.toml](../pixi.toml) 管理。新增依赖用 `pixi add 包名`，也可以编辑清单后运行 `pixi install`，将清单与锁文件一起保存。若要直接运行脚本，先在项目根目录运行 `pixi shell`，再进入实验目录。图形界面仍需系统提供显示服务，设备访问权限由宿主机管理。

## SO-101 主从遥操作

默认 `pixi run teleop` 只读主臂、预演目标。位置取 J5 轴心上的虚拟 TCP，Rz 默认取整条主臂的倾斜校正偏航。用 `pixi run teleop --mapping wrist` 对照原来的 J5 独立滚转映射。实机先用 `pixi run teleop --live --arm-only` 仅测 FR5，再用 `pixi run teleop --live` 联动已使能的 EPG40。单次只运行一个控制端。实机按住 F 才会接合，松 F 减速，空格中止，L 切换精调（XYZ ×0.3，Rz ×1）和粗调（XYZ ×1.5，Rz ×1）。跟随器使用速度前馈与位置反馈，理想目标、已确认指令和从臂反馈分别显示。按住 F 停手后仍可能短暂补跟，松 F 清空目标并减速。开始前请读 [预演与实机验收说明](internal/docs/SO101主臂预演.md)。本次改动只经离线模拟验证，尚未接入数据集采集。

预演和实机都可以用 `--fine-scale 0.3 --coarse-scale 1.5` 指定本次倍率。已验证 `step3` 后可显式选择 `--stage final`（精调 35 mm/s、8°/s）。使用 `--stage trial` 时，两档均限制在 35 mm/s、8°/s，工具 0 法兰 Z 上界为 540 mm。省略级别仍为 baseline。默认法兰范围已按起点附近的单轴净空扩大，接合前请核对[调试范围与限速](internal/docs/SO101主臂预演.md#调试范围与限速)。

新控制器使用 `--stage adaptive`，旧 `tracking` 保留对照，不传参数仍为 `baseline`。明天先按[独立轨迹控制器验收说明](internal/docs/SO101主臂预演.md#adaptive-独立轨迹控制器)做空载、小幅、仅 FR5 的检查。新控制器在饱和时会舍弃部分运动量，手柄回到起点后从臂可能存在偏移。尚未进行该控制器的实机验收。

```bash
pixi run teleop-compare --feedback                        # 完全离线，读取已有 CSV
pixi run teleop --stage adaptive                          # 只读主臂，查看几何映射
pixi run teleop --stage adaptive --live --arm-only --full-trace  # 允许 FR5 运动
```

`pixi run teleop --stage tracking` 可预演上一版。精调和粗调的上层平移请求上限分别为 70 和 150 mm/s，Rz 请求上限均为 45°/s。补跟和制动约束使实际发令上限约为 36.40 mm/s 和 8.33°/s，关节或反馈限速可能进一步降低速度。保留 trial 的实机工作范围。使用 `pixi run teleop-benchmark --stage tracking` 对比原始输入需求和限幅后的模拟指令。

## 单独记录 SO-101 操作速度

退出占用 SO-101 串口的程序（包括遥操作和预演窗口）。只连接幻尔 SO-101 即可，不需要 FR5、夹爪或相机。看到“开始记录”后直接用手移动幻尔机械臂，无需按 F。程序只读主臂寄存器，核对标定和力矩关闭状态，不向任何机械臂发送运动指令。

```bash
pixi run so101-speed                  # 默认记录 60 秒，Ctrl+C 可提前保存
pixi run so101-speed --seconds 90     # 自定义记录时长
```

按自然操作速度做三轴平移、正反向旋转和组合运动，动作间短暂停顿。手腕尽量保持朝下。原始位姿使用与遥操作相同的 J5 轴心虚拟 TCP、倾斜校正偏航，保留 SO-101 自身基坐标，不乘精调或粗调倍率。没有离合、跟随误差或从臂限速导致的记录中断。

每次生成一个 `机械臂运动控制/so101_speeds/so101_*.csv`，已排除在 Git 外。按约 100 Hz 逐行写入，终端每秒显示一次进度。保留本机单调时间、相对时间、采样间隔、原始编码器 j1～j6、J5 角、腕轴倾角、master_x/y/z（mm）和连续 master_yaw（°）。vx/vy/vz、合速度 speed_mm_s 及有符号角速度 rz_deg_s 使用最近 6 个采样间隔的实际时长 window_s（约 60 ms）计算。

起始窗口不足时速度留空。倾角超过 60° 时继续记录 XYZ，偏航留空。偏航恢复或采样间隔超过 30 ms 时开启新的 yaw_segment，不跨段计算角速度。串口读取异常会终止记录，保留已写入的样本。

## 真实数据采集

录制程序和 `recordings/` 已移至 [真实数据采集](../真实数据采集/readme.md)。在根目录运行 `pixi run record`，使用前请关闭直读看板或切换至采集旁路。

## 重新设置实验起点

在 `机械臂运动控制/` 下运行。先退出其他控制端，将机械臂调到希望保存的位置，确认手动模式、已使能、静止、力反馈正常，工具号与工件号均为 0。核实腕部、支架、夹爪和线缆在整个旋转路径上有净空，确保现场可随时急停。固定法兰中心时，指尖仍会沿弧线移动。

```bash
pixi run python set_start_pose.py         # 只读检查并打印目标
pixi run python set_start_pose.py --live  # 重新读取当前 XYZ，通过预检后保存、调整姿态并闭合夹爪
```

程序将当前控制器 TCP 的 XYZ 与 (180°, 0°, 当前起点文件的 Rz) 组合，逐段检查连续逆解、软限位及正解。预检失败不改起点。通过后将旧文件备份至 `internal/start_pose.previous.json`（只保留上一版），再将新 TCP 和对应关节解写入 `internal/start_pose.json`，最后复用 reset 的 ServoJ 关节伺服和到位检查。若动作失败或中断，新起点仍保留。已在容差内时跳过机械臂运动，仍会执行夹爪闭合检查。预检不包含环境碰撞检测。

## 自动复位

在 `机械臂运动控制/` 目录运行 `pixi run python reset.py` 只读预检。按工具 0 法兰中心保存 [当前起点](internal/start_pose.json)，XYZ 单位 mm，角度单位 °。新相机支架安装后，保留目视对齐时的 XYZ，目标姿态为 (180°, 0°, 136.5°)，关节角由逆解得到。实验零角取起点文件中的 Rz。调整前后的现场图片及原始位姿仅保存在本地。

**只有加 `--live` 才会真实运动，两个程序都会在停稳后自动闭合夹爪，注意夹伤风险。** 先退出其他控制程序，确认机械臂手动、已使能、静止且无故障，工具和工件号为 0，空载、无接触，夹爪已使能。检查整个运动路径、支架、线缆和夹爪闭合区域，确保人员远离并可随时使用实体急停。若仍处于插接状态，应先退出接触。程序不做避障、先抬升或自动拔出。

```bash
cd ~/桌面/毕业设计/机械臂运动控制
pixi run python reset.py         # 仅检查机械臂，不操作夹爪
pixi run python reset.py --live  # 确认路径和闭合区域安全后单独执行
```

- 起始距离、姿态和各关节与目标的差值不设固定门槛。笛卡尔直线插补、逐周期求解关节目标并以 ServoJ 复位，平移上限 25 mm/s，姿态变化上限 5°/s，采用三次平滑插补，平移与姿态同步完成。小行程、加减速及同时旋转时实际速度可能更低。
- 继续预检控制器版本、参考逆解连续性、软限位、正解和目标关节构型。Rz 采用最短角差插补，逆解时才将 Rz 归一化，可跨越 ±180°。除竖直附近 ±0.3° 的 Rx 表示切换外，Rx/Ry 跨界、无连续逆解或接近关节限位时拒绝执行。各关节每周期目标变化限制为 0.16°，规划可能相应延长复位时间。运行中检查安全状态、力变化和反馈延迟。跟踪保护只按近期同向进展计算余量，平移最多增加 2.5 mm，姿态最多增加 0.5°。力阈值未放宽，大角度变化引起的重力变化也可能触发中止。
- 机械臂到位并停稳后再次检查 TCP，夹爪自动请求位置码 255，沿用键盘默认闭合力码 64、速度码 16。闭合过程中检测到接触即完成，无接触时等待闭合到位。已经闭合或已报告闭合接触时不重复夹紧。未使能时不自动寻位，请按需单独执行 `pixi run init-gripper`。故障、超时或仅有张开方向接触均不视为成功。Ctrl+C 仅请求停止，不能替代实体急停。

## 顶层入口

| 命令 | 用途 |
|---|---|
| `pixi run teleop` | SO-101 主臂只读采样与主从映射预演。 |
| `pixi run so101-speed` | 只读 SO-101，独立记录 XYZ、Rz 和操作速度，不连接 FR5。 |
| `pixi run teleop --live --arm-only` | F 接合时跟随 XYZ 和所选偏航输入，不打开 EPG 串口。 |
| `pixi run teleop --live` | F 接合时同时控制 FR5 和 EPG40，未使能的夹爪会阻止接合。 |
| `pixi run teleop --live --arm-only --stage trial --full-trace` | 两档测试，保存全程诊断。先预演并确认扩展高度的现场净空。 |
| `pixi run teleop --live --arm-only --stage final --full-trace` | 新版精调实机测试，记录完整轨迹，不打开夹爪串口。 |
| `pixi run teleop --live --arm-only --full-trace` | 实机仅控制 FR5，每次接合记录全程诊断 CSV。去掉 `--arm-only` 会联动夹爪。 |
| `pixi run teleop-benchmark` | 使用最近的 SO-101 测速 CSV 离线比较精调与粗调，不连接设备。 |
| `pixi run teleop-replay` | 离线分析最近一次保存的遥操作会话或故障。可追加 CSV 绝对路径。详见[故障诊断](internal/docs/SO101主臂预演.md#故障诊断)。 |
| `pixi run dashboard` | 直读关节、原始六维力、夹爪开度和三路彩色预览，显示频率及异常。见 [看板说明](internal/docs/看板使用.md)。 |
| `pixi run dashboard --passive` | 只检查采集心跳。3 秒预警、6 秒超时。 |
| `pixi run init-gripper` | 输入 INIT 后可能触发夹爪全行程寻位。先清空夹持区，避免夹手或释放工件。 |
| `pixi run keyboard` | 键盘预演。省略 --backend 时默认 ServoJ 低速档。只有显式加 --live 才控制实机，先读 [键盘控制说明](internal/docs/键盘控制.md)。 |
| `pixi run keyboard --backend servoj` | 关节伺服预演。显式选择默认后端，实验角以起始 Rz 为零，目标范围 ±90°，实机仅验证过低速 Z 轴短行程。详见 [ServoJ 说明](internal/docs/键盘控制.md)。 |
| `pixi run python set_start_pose.py`（在实验目录下） | 预检新起点。加 `--live` 后保存并调整姿态，停稳后闭合夹爪。 |
| `pixi run python reset.py`（在实验目录下） | 只读预检。加 `--live` 后自动复位并闭合夹爪。 |
| `pixi run record` | 独立采集 10 秒观测，支持旁路看板。 |

键盘与 SO-101 遥操作默认使用闭合力码 64，张开力码和速度码均为 16。键盘可用 `--grip-force 32`、`48` 或 `64` 覆盖本次 J 闭合力码，详见[试握说明](internal/docs/键盘控制.md#对比-usb-抓取时的闭合力)。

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
