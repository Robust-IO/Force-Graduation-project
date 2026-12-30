# FR5 水平 USB-A 插接仿真

本页为原双指夹持方案。新增的[固定夹具模式与完整子模块快照](../06_USB专用夹具/README.md)复用本页的流式采集、力传感和渲染接口，使用独立配置。需要恢复最新版本时只应用 06 的完整补丁。

[打开本机回放入口](回放入口.html) · [完整接近视频](outputs/data/from_home/0000000_axial/rgb/overview.mp4) · [高误差下的自主重试](outputs/diagnostics/ppo_reentry/index.html) · [试验结果](试验结果.md) · [待现场确认](待现场确认.md)

**现在可以离线生成已夹持 USB-A 的接近、碰撞、退让、重新对准、插入和失败记录。** 机械臂、夹爪、力传感器和三台相机都可以关机。任务名为 `fr5_horizontal_usb_a`。FINEST 内部用原生 MuJoCo 模拟 FR5 六个关节，接入 CPU 版 SB3 训练和评估。记录、渲染和查看可以分开运行。

当前基座、工装和相机绝对安装位姿仍有估计量，力通道与碰撞参数尚未完成实物验证。轨迹用于仿真研究，不能直接发送给真实机器人。任务从已经夹持插头开始，不学习从桌面抓取。Type-C 只保留在分线器外观中。

![整臂、插口剖面、三台彩色相机及接触曲线](outputs/data/suite/retry/rgb/frame_0102.png)

## 先看已有结果

在毕业设计根目录运行。已有页面不需要服务器或 Python 进程，打开后选案例并播放。切换回合、三机视图或力来源时，看板会同步更新曲线。物理与策略数据保存在原目录，单独移动 HTML 会断开视频链接。

```bash
xdg-open "仿真搭建与数据生成/05_FINEST定向改造/回放入口.html"
```

要在 MuJoCo 中绕机械臂观察，可以打开冻结轨迹。0 自由视角、1 整臂、2 剖面、3/4 双腕、5 全局，空格暂停、R 重播、Esc 退出。此窗口显示针孔视角。训练图像的标定畸变由离线渲染应用。

```bash
OUT="$PWD/仿真搭建与数据生成/05_FINEST定向改造/outputs"
pixi run --locked -e finest fr5-view "$OUT/data/from_home/0000000_axial"
```

| 批次 | 内容 | 回合数 |
|---|---|---:|
| [从实验起点接近](outputs/data/from_home/index.html) | 用历史工具 0 起点，连续移动至面板前，再经历 5 次回撤 | 1 |
| [固定案例](outputs/data/suite/index.html) | 直插、小偏差、反向偏差、轴向力与力矩对照、受阻、反插、高度与角度错误 | 9 |
| [同起点配对](outputs/data/paired/index.html) | 12 组起点各运行估计位姿粗对准、纯轴向力搜索和力矩辅助搜索 | 36 |
| [模仿学习策略](outputs/data/learned_recovery/index.html) | 仅用轴向力，包含网络独立回撤后成功、超时与滑移 | 12 |
| [六维力 PPO](outputs/data/learned_full/index.html) | 初期训练种子 8471 的独立推理，同一组前 12 个测试起点 | 12 |

另有[完整六维力 PPO 在高误差下两次主动回撤](outputs/diagnostics/ppo_reentry/index.html)。该案例由评测结果事后选出，专供检查动作，未重复计入上表或成功率。

## 自己生成一批

项目沿用根目录 Pixi，配置信息在 [pixi.toml](../../pixi.toml)。各任务的工作目录不同，以下命令从毕业设计根目录执行，输出使用绝对路径。文件名中有中文时，Hydra 的参数值需要保留一层引号。已存在的采集目录会被拒绝覆盖。

```bash
OUT="$PWD/仿真搭建与数据生成/05_FINEST定向改造/outputs"
BATCH="$OUT/manual/$(date +%Y%m%d_%H%M%S)"
pixi run --locked -e finest fr5-collect --case retry --from-home --output "$BATCH"
pixi run --locked -e finest fr5-render "$BATCH" --resume
pixi run --locked -e finest fr5-check "$BATCH" --require-rgb
pixi run --locked -e finest fr5-report "$BATCH"
xdg-open "$BATCH/index.html"
```

用下面任一组参数替换第一条采集命令中 `--case retry --from-home` 的位置。默认从孔前 8 mm 开始，适合高效采样。加 `--from-home` 只适用于脚本，先走接近段，再开始近孔操作。接近段的长度和持续时间依目标插孔、凸出长度和预设偏差而变。

| 参数 | 作用 |
|---|---|
| `--case suite` | 生成前述 9 项指定案例及失败对照 |
| `--method axial --episodes 10 --seed 90000` | 随机三孔、凸出 12–20 mm、允许多次回撤，适合先生成纠偏示范 |
| `--method paired --episodes 10 --seed 90000` | 三策略逐种子配对，共 30 条，每种设置共用同一起始条件 |
| `--method moment --set environment.port=2 --set 'environment.protrusion_mm=[17,17]'` | 右侧插孔、凸出 17 mm，额外用模拟 Tz 选方向 |
| `--checkpoint "$OUT/rl/recurrent_full_s8474" --seed 71028` | 从可信本地模型推理，加载该次训练的参数及归一化统计 |
| `--metrics-only` | 附加到上述命令，仅写评测表。该模式没有物理记录，不能事后生成视频 |

`fr5-render --preview` 只生成首、中、末三个时刻的总览图。默认 `--visuals auto` 优先使用本机 CAD 缓存，缺失时用图元。强制指定 `--visuals cad` 后缺少缓存会报错。`fr5-render --resume` 可校验并跳过已有的同配置成品。重做报告用 `fr5-report "$BATCH" --output "$BATCH/review2.html"`。

## 原始时钟与读数

| 数据 | 格式与时钟 | 含义 |
|---|---|---|
| 场景、元数据 | `scene.xml`、`episode.json` | 固定物理模型、起点、坐标、种子、观测顺序、成功和失败原因、文件摘要 |
| 物理 | `physics.npz`，1,000 Hz | 积分前状态、关节、法兰、夹持、原始六维力、接触、插头真值和控制量 |
| 伺服 | `servo.zarr`，125 Hz | 关节和夹持、每 8 ms 的指令及上一段可用力窗 |
| 策略 | `policy.zarr`，25 Hz | 实际 31 维输入、四维动作、奖励与真实执行长度，最后一拍可提前终止 |
| RGB | `rgb/camera_0.mp4` 至 `camera_2.mp4`，30 Hz | 未叠字 640×480 RGB。曝光时刻、取用的物理时刻和索引见 `frame_times.npz` |
| 人工复查 | `rgb/overview.mp4`，30 Hz | 1920×1080，总览含真实几何误差、未来曲线和标签，**不得作为策略输入** |

原始时间轴相互独立，各路使用同一仿真时钟，尚未模拟各相机漂移或硬件传输延迟。只在读取训练样本时可选地取不晚于该决策的最近一帧。关节以 rad 保存，工具 0 位姿由读取器换至基座坐标，输出 mm、角度与独立四元数。实机采集的关节是度、时间戳为单调时钟纳秒，跨域合并前要转换单位及校正参考系。模拟夹爪只给实际开度，不虚构 Modbus 状态码。

```bash
cd FINEST
pixi run --locked -e finest python - <<'PY'
from benchmark.fr5_reader import EpisodeReader

folder = "../仿真搭建与数据生成/05_FINEST定向改造/outputs/data/suite/retry"
with EpisodeReader(folder) as reader:
    raw = reader.stream("physics")
    print(raw["timestamp"].shape, raw["wrench_raw"].shape)
    row = next(reader.policy_observations())
    print(row["joint_positions"], row["tcp_pose"], row["gripper_state"])
    print(row["camera_0"].shape, row["measurement_ready"], row["timestamps"])
PY
cd ..
```

只给策略使用允许的通道。读取器将最近一条未屏蔽的力放在 `audit.wrench_raw`，其余观察只给已处理力及掩码。当前 PPO 和脚本专家使用带噪的初始相对位姿估计与本体反馈，RGB 由轨迹离线生成，尚未实现图像到动作的端到端策略。

## 更新相机时只重渲染

[光学配置](../../FINEST/assets/mujoco/fr5_usb/cameras.json)采用重估的双腕内参和 155.953 mm 腕间基线。当前前腕到夹具仍按 CAD，全局位姿按场景估计。下面以旧双腕解作对照，生成新文件，不覆盖默认结果。旧解和新解的取帧时间一致，选择 `--keep-unchanged` 后会校验并原样保留未调整的相机流。

```bash
OUT="$PWD/仿真搭建与数据生成/05_FINEST定向改造/outputs"
EP="$OUT/data/suite/retry"
OTHER="$OUT/optics_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OTHER"
pixi run --locked -e finest fr5-camera-profile ../03_相机标定/双腕相对外参_20261229.json --output "$OTHER/cameras.json"
pixi run --locked -e finest fr5-render "$EP" --profile "$OTHER/cameras.json" --output "$OTHER/rgb" --keep-unchanged
```

以后有通过留出检查的标定文件，可把上面的双腕相对文件换为绝对路径，增加 `--episode "$EP"` 采用该回合内的估计安装变换，或使用 `--registration 文件.json` 传入实测的 `T_stage_tool` 与 `T_base_world`。只接受相机身份、分辨率和标定状态匹配的数据。没有通过验收的解不应用到场景。若安装变化影响真实质量分布、碰撞体、工装位置或夹具受力，应重跑物理。

## 代码与恢复

- [任务和成功判据](../../FINEST/docs/fr5_horizontal_usb_a.md)、[手臂建模与来源](../../FINEST/docs/fr5_arm.md)、[资产尺寸](../../FINEST/assets/mujoco/fr5_usb/dimensions.json)、[任务参数](../../FINEST/config/fr5_horizontal_usb_a/sb3/default/environment.yaml)。
- [训练与恢复](../../FINEST/docs/fr5_training.md)、[专家模仿初始化](../../FINEST/docs/fr5_warmstart.md)、[数据格式](../../FINEST/docs/fr5_dataset.md)、[观察读取](../../FINEST/docs/fr5_reader.md)、[光学模型](../../FINEST/docs/fr5_optics.md)。
- [export_assets.py](export_assets.py) 从前一阶段实测场景、相机标定与本机保存的起点导出基础输入。运行现有任务直接用已导出的资产。仅在本机 CAD 缓存缺失且对应 STEP 文件都可用时，另运行 `pixi run --locked -e cad fr5-arm-cad` 和 `pixi run --locked -e cad fr5-tool-cad`。渲染网格与接触包络分开，缓存不会随补丁分发。

FINEST 是独立子模块。当前本机已经改好，无需再打补丁。此目录的 [FINEST-bbdb5e2.patch.gz](FINEST-bbdb5e2.patch.gz) 保存子模块代码、测试、工作站资产及配置。仅当另一个未修改的副本停在 `bbdb5e2bd195f8e58ed43138a3cea207394fc19c` 时，从毕业设计根目录执行以下恢复步骤。补丁含本项目的相机配置与模拟用工具 0 起点，分享前应检查设备标识与实验室信息。视频、权重、标定原图、控制器记录和厂商网格未打包。

```bash
PATCH="仿真搭建与数据生成/05_FINEST定向改造/FINEST-bbdb5e2.patch.gz"
gzip -dc "$PATCH" | git -C FINEST apply --check -
gzip -dc "$PATCH" | git -C FINEST apply -
pixi run --locked -e finest fr5-test
```
