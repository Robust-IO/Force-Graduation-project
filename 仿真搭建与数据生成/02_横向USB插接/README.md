# Phase 1 · 横向 USB-A 插接

已用真实场景尺寸完成 1:1 的 MuJoCo 夹具、插头与插孔局部接触仿真，保留世界向下的重力。任务起点已夹住插头，左右夹指靠摩擦夹持一个自由刚体。使用 XYZ 和 Rz 伺服平台近似末端，当前示例主动控制横移和推进，不依赖整臂关节动力学。没有向实机发送运动指令。

[恢复视频](outputs/validated/retry/rgb/overview.mp4) · [直接插入](outputs/validated/direct/rgb/overview.mp4) · [反插受阻](outputs/validated/flipped/rgb/overview.mp4) · [力矩引导](outputs/validated/retry_moment/rgb/overview.mp4) · [全部回合](outputs/validated) · [验证摘要](outputs/validated/summary.json)

![一次受阻回撤的三个相机和剖视图](outputs/validated/retry/rgb/frame_0085.png)

## 在项目根目录运行

环境沿用 Phase 0 的 finest。需要已检出 FINEST 子模块，当前使用 bbdb5e2。直接运行下列第一条即可观看本机已生成的视频。

```bash
ffplay -autoexit 仿真搭建与数据生成/02_横向USB插接/outputs/validated/retry/rgb/overview.mp4

# 新建一个回合，只算物理和控制
pixi run --locked -e finest usb-sim --case retry --port 1 --protrusion 17 --offset 0.92 --output outputs/demo17

# 先看三张图，再生成三路视频及剖视总览
pixi run --locked -e finest usb-render outputs/demo17 --preview
pixi run --locked -e finest usb-render outputs/demo17

# 同一回合可换光学参数重渲染，选择新的输出目录
pixi run --locked -e finest usb-render outputs/demo17 --calibration ../03_相机标定/双腕相对外参_20261229.json --output outputs/demo17/other_rgb
```

Pixi 的 usb 系列任务工作目录是本目录，路径参数以这里为起点。新回合拒绝写到已有目录。未指定输出目录时，usb-sim 自动以时间命名。

| 参数 | 含义 |
|---|---|
| `--case direct / adjust / retry / blocked / flipped / height` | 名义对准、单次小偏差恢复、多次恢复、偏移不纠正、上下翻转、竖向错位 |
| `--port 0 / 1 / 2` | 面向分线器，从左到右的三个 USB-A。最左 Type-C 暂作外观示意 |
| `--protrusion` | 朝向插孔的指垫前缘到金属尖端，单位 mm，默认 12，允许 12–20 |
| `--offset / --height / --yaw` | 初始 X 偏差、Z 偏差和 Rz 偏角，单位 mm、mm、° |
| `--clearance` | 白色绝缘件等效碰撞包络的缩减量，默认 0.10 mm。可用 0 做实测尺寸刚性对照 |
| `--search axial / moment` | 受阻后默认仅依赖轴向力交替搜索。对照算法额外用仿真 Tz 决定方向 |

## 实测尺寸、照片判断和假设

[dimensions.json](dimensions.json) 按部件列出尺寸。几何输入单位 mm，MJCF 和变换平移单位 m。现场朝向采用 ORICO 标志倒置的[母座正面](../真实场景图片/分线器插孔正面画面.jpg)。面向插口，世界 +X 向右、+Y 插入、+Z 向上。桌面为 Z=0，中间 USB-A 外面板中心为 (0,0,191) mm，另两口横向相隔 23 mm。世界坐标尚未实测配准到 FR5 基座。

- 桌面 420 × 480 mm，高 615 mm。红架外形 370 × 195 × 295 mm、腿直径 18.5 mm，底层障碍高 50–65 mm，挡板高 135–185 mm。分线器宽 110、深 45.5、高 22.5 mm。孔高由 185 + 12.5 − 4 − 5/2 = 191 mm 得出，与实测约 190 mm 接近。
- [公头端面](../真实场景图片/USBA公头正面画面.jpg)拍摄时白色件朝下。[真实夹持方向](../真实场景图片/机械臂夹持USB正面俯拍图.jpg)为白色绝缘件朝上、金属两孔朝上，对应蓝色舌片偏下。金属壳外形 12.1 × 4.5 × 12 mm，壁厚 0.4 mm。照片上壳体约 1100 像素宽，角部过渡约 55–70 像素，先取外圆角 0.65 mm，用每角三段弦近似。金属壳由独立壁和角片组成，空腔参与碰撞，四个触片仅作显示。
- 红色胶带区宽 13.7、高 6.2、长 13.5 mm。[夹持侧视](../真实场景图片/机械臂夹持USB侧面图.jpg)按金属长度换算，估计该次凸出约 17 mm，指垫沿插入方向约 10.5 mm。夹持范围变化通过移动夹具相对插头的初始位置实现，未改变金属壳长度。20 mm 凸出时夹持重叠长度只剩约 5.5 mm，实物稳定性仍待核对。
- [插到底照片](../真实场景图片/USB插头插入分线器后图片.jpg)可见外壳和胶带之间还留有金属段。本版以分线器面板为零，按金属露出量推算轻微阻力点 4.5 mm、最终止挡 10.5 mm。母座金属口内缩 1.5 mm，所以相对该口分别为 3 和 9 mm。若卡尺是从内缩的金属口测起，应相应修改深度基准。面板开窗单边比金属口大 0.30 mm、舌片从面板后 2.5 mm 开始均为估计。
- 母座内宽 12.5、高 5 mm，蓝色件厚 1.5 mm，上空隙 2.8 mm，左右各约 1 mm。外壳名义单边间隙分别为 0.20 和 0.25 mm。公头内部高度 4.5 − 2 × 0.4 − 2.2 = 1.5 mm，恰好等于蓝色件厚度。按刚体处理会让内部配合几乎没有容差。保留实测白件外观，用独立的等效碰撞件做尺寸敏感性扫描。这个简化会使显示外观与碰撞面有最多 0.10 mm 的差异。
- 腕部采用用户测得的分段高度，传感器段暂按 9 + 2 + 10 + 7 = 28 mm 解释，夹爪适配盘 16 mm，板厚 4 mm，板底到夹持中心约 130 mm。法兰到夹持中心暂取 162 mm，力矩参考点距夹持中心约 148 mm。质量、惯量、指垫预紧、摩擦、弹片、线缆反力、传感器安装轴向都没有通过实物加载辨识。夹爪仿真预紧参数 4 N 是试验值，与真实 EPG40 控制码 64 没有换算关系。仅建短线尾外形，不模拟柔性线缆。
- 分线器位置、指垫轮廓、支架和相机机身使用近似几何。D405 视角根据高分辨率 RGB 中的支架腿、弯管、面板角及插孔等 14 个手工对应点估算，联合微调架体与面板的相对位置后拟合约 2.2 px。此几何拟合仅用于视角预览。真实 [双腕相对变换验收](../03_相机标定/双腕验收_20261229.md)给出 153.800 mm 光心间距。前腕绝对位置仍以支架 CAD 为初值，后腕由前腕与实测相对姿态相乘。

## 物理与恢复验证

[六方向单位载荷](outputs/validated/unit_loads.json)均检查过正负号。沿模拟 site 的一个方向施加单位外力，并在上游抵消广义载荷，去基线的传感器读数为负单位响应。作用点移到下方 148 mm 时，沿 +Y 加 1 N 同时得到 −0.148 N·m 的 Tx。插入受阻时外部力沿 −Y，所以这里使用传感器 +Fy 触发退让。力和力矩的实际测点与表达坐标由 [MuJoCo force/torque 定义](https://mujoco.readthedocs.io/en/3.4.0/XMLreference.html#sensor-force)决定。实物方向尚未核准，不能把这些符号或阈值直接用于 FR5。

[1,450 个刚性几何检查](outputs/validated/rigid_scan.csv)包括正向、翻转、四种等效内间隙、不同深度和 X/Z 偏差，扫描步长 0.025 mm。深度 9 mm 时，按原始内件尺寸，仅 Z=+0.05 mm 这一采样高度无穿透。默认缩减量 0.10 mm 时，水平和垂直分别单轴扫描得到 X 约 ±0.20 mm、Z 约 ±0.05 mm 的无穿透区间。只扫描单轴，不能把两个区间的笛卡尔积当作所有姿态的容许范围。

控制器按 125 Hz 输出增量，1 kHz 物理步中均匀更新目标。每轮先稳定夹持 250 ms，再用 100 ms 求静止基线。控制器仅使用之前的 8 ms 六维力均值减基线和累计指令。没有将插头尖端真值、碰撞信息、初始偏差传给搜索控制器。推进过程中近止挡前出现轴向力超过 0.65 N 时，退到名义面板外 1.25 mm，再横移重试。搜索步长 0.32 mm，最多 8 次。默认交替搜索，moment 对照额外使用 |Tz| 大于 0.0015 N·m 时的符号。实际 raw Tz 已发现异常，详见[实机核查](../04_力传感器标定/实机核查_20261229.md)。

成功要求最终连续至少 250 ms 保持深度 10.5 ± 0.15 mm、横向误差不超过 0.20 mm、高度误差不超过 0.15 mm、总转角小于 2°，且以保持阶段结束。全程应维持双指接触，尖端相对夹持漂移小于 0.5 mm、刚性接触穿透小于 0.15 mm、没有夹具撞到固定障碍物。该判据只验证局部几何就位，不验证 USB 电气连通。

![恢复对照](outputs/validated/recovery_comparison.png)

[8 个指定样本](outputs/validated/examples.csv)中，直插最终深度 10.500 mm。偏移 0.32 mm 时回撤一次成功。偏移 +0.92 mm 时纯轴向触发交替搜索 5 次成功，力矩辅助 3 次成功。相同偏移禁止纠偏则停在面板。反插在舌片处最深约 2.516 mm，高度偏差 +0.4 mm 最深约 1.506 mm，偏航 4° 最深约 7.326 mm，后三者均失败并退回。

[24 组配对试验](outputs/validated/paired.csv)共 72 条，种子 20261229。三策略共享每组的初始条件，目标插孔依次轮换。凸出先覆盖 12 和 20 mm 两端，再在区间内均匀抽样。偏移 X 在 ±1.18 mm、Z 在 ±0.018 mm、偏航在 ±0.35° 内均匀随机。Z 和偏航范围刻意较小，实验主要验证横向纠偏。

| 策略 | 成功 | 重试后成功 | 成功回合平均总时长 |
|---|---:|---:|---:|
| 受阻即退出 | 4/24 | 0 | 2.728 s |
| 轴向力触发，左右交替尝试 | 23/24 | 19 | 4.475 s |
| 轴向力触发，Tz 判断调整方向 | 24/24 | 20 | 3.697 s |

不纠偏组同样读力以停止，不能作为无力输入的消融实验。成功回合均值使用各自成功子集，时间包含重试和保持。第 008 组仅轴向搜索耗尽预算未能插入，该[失败样本](outputs/validated/pair_008_axial/rgb/overview.mp4)单独保留。以上数字只报告当前脚本、简化接触模型和小范围初始分布下的行为。没有训练策略，也没有验证部署成功率。

## 数据格式与复现

FINEST 原始代码未修改。本阶段使用它的 [ZarrEpisodeStore](../../FINEST/benchmark/storage.py) 和 [Mp4VideoWriter](../../FINEST/benchmark/video_writer.py)，另建水平任务脚本。没有向上游 Panda 七关节契约填充虚构关节值。数据集格式名为 `horizontal_usb.v1`。

| 每个回合的文件 | 数据 |
|---|---|
| `scene.xml`、`episode.json` | 冻结的几何和物理模型、参数、被测策略、坐标约定、事件、成功与质量检查 |
| `physics.npz` | 1 kHz，时间、qpos、qvel、求解器热启动、控制输入、原始六维力、基线及仿真真值。尖端、接触、滑移和阶段等仅供诊断 |
| `control.zarr/data` | 125 Hz，控制前位姿、夹爪开度 m、力、基线、上一窗口去基线均值与本次增量 (dx,dy,dz,dRz)，单位 mm 和度 |
| `rgb/camera_{0,1,2}.mp4` | 30 Hz，三路独立 640×480 彩色视频，H.264 有损编码 |
| `rgb/frame_times.npz` | 标称图像时间、选取的物理步索引、该物理步实际时间。三路仿真相机共享仿真时钟 |
| `rgb/overview.mp4` | 人工检查用。剖视隐藏近侧指垫、部分插头和插口侧壁，并叠加真值与力曲线，不进入模型输入 |
| `fr5_assumed/` | 仅 retry 样例提供[离线六关节预测](FR5运动学映射.md)。坐标配准为明确假设，不能用于实机发令 |

仿真在 `mj_step` 积分前保存状态，按[官方步进顺序](https://mujoco.readthedocs.io/en/3.4.0/programming/simulation.html#simulation-loop)读取同一物理时刻的传感器值。控制流使用动作前已完成的力窗口，首条原始力取自稳定期末帧，时间为 −0.001 s，首个去基线输入设为零。图像使用不晚于目标时刻的最近物理状态，间隔为 33 或 34 步。重渲染只做 `mj_forward`，逐渲染帧比较六维力，超差即停止。默认内参来自三台相机的实际 RGB 流。D405 使用 [RealSense 2.59.2](https://github.com/IntelRealSense/librealsense/blob/e535e2445cfd00c31f67761ec13e0f99cb31c2dc/src/rs.cpp#L4526-L4553) 的畸变模型，本机按逆畸变映射实际范围，在针孔图四周各多渲染 6 px，再重采样为 640 × 480，避免重复边缘颜色。用 4,800 个采样点与实际 SDK 反投影对照，最大映射差小于 0.00006 px。该数值仅检验数学转换。

```bash
# 新建完整批次，正式复现请使用一个尚不存在的目录
pixi run --locked -e finest usb-check --output outputs/recheck --pairs 24
pixi run --locked -e finest usb-render outputs/recheck --batch
pixi run --locked -e finest usb-check --readback outputs/recheck
pixi run --locked -e finest usb-test
```

用 `--batch --output` 指定单独的渲染根目录时，可用 `usb-check --readback 原批次目录 --rgb-root 新渲染根目录` 交叉检查。批量渲染重复运行会跳过输入、配置相同且有成品标记的回合。若途中断在一个未完成的目录，先选新的输出目录并保留原结果。切换真实手眼或全局外参时，向渲染器传入 `--calibration` 和对应的 `--registration`，仅改变光学参数可复用原轨迹。若实际更改夹具的质量、碰撞外形、接触间隙或重心，仍应重新仿真。

本机 [完整回读](outputs/validated/verified_readback.json) 共 80 个回合，55 成功、25 失败，267,368 个物理步、33,421 个控制步，320 个视频全部解码，每路累计 8,057 帧。成对回合共享初始条件，未来训练与验证应按配对组拆分。这里未形成正式训练集。原始输出和视频由 Git 忽略。
