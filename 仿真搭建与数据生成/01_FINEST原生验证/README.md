# Phase 0 · FINEST 原生 MuJoCo 可行性验证

2026-12-27 | Linux x86-64 | Panda · USB-A V3 · insert_only | [上游版本 bbdb5e2](https://github.com/Awilekong/FINEST/commit/bbdb5e2bd195f8e58ed43138a3cea207394fc19c)

**建议进入小规模横向插接验证。** 官方环境可以读出腕部六维力，实际仿真可以构造直接插入、接触微调、回撤重试和最终失败的样本。最值得先复用的是接触几何、传感器和数据接口。原生任务依赖世界 Z 轴，不能直接旋转模型后批量训练。

[带曲线的恢复视频](outputs/wrench/recovery_annotated.mp4) · [六维力与恢复轨迹](reports/六维力与恢复轨迹.md) · [碰撞验证](reports/碰撞验证.md) · [场景验证](reports/场景验证.md) · [专家与采集](reports/专家与采集.md) · [固定轨迹诊断](reports/golden诊断.md)

![恢复回合，琥珀色为接触，深度向孔内为正](outputs/wrench/preview.png)

## 逐项验收

| 项目 | 实测结论 | 证据 |
|---|---|---|
| 0.1 环境与官方基础测试 | Pixi 独立环境安装成功，pip check、上游 Ruff、两个配置解析、两个五步渲染均通过。CPU CI 测试 350 通过、26 跳过、1 失败，唯一失败为 gear_insert 数值回归，USB-A 单独对照通过。 | [环境](outputs/logs/versions.txt) · [pytest](outputs/logs/pytest.log) · [JUnit](outputs/logs/cpu.xml) |
| 0.2 USB-A 可视化 | EGL 和 GLFW 窗口均已运行。10 个种子各运行 100 步，抓持相对漂移 0.064–0.247 mm，末端本身并非静止。 | [四视图](outputs/scene/four_views.png) · [原始结果](outputs/scene/scene_report.json) |
| 0.3 六维力 | 500 Hz 物理步原始值与 50 Hz 控制步末值对应；去皮、滤波及六方向单位载荷检查通过。 | [轴向校验](outputs/wrench/axis_check.csv) · [深度与力](outputs/wrench/force_vs_depth.png) |
| 0.4 插头与插孔 | 静态 228 + 1672 个姿态。名义单边间隙 0.25 mm。固定角度下探 4 组均未到底。 | [碰撞体](outputs/geometry/collision_above_oblique.png) · [偏移扫描](outputs/geometry/xy_depth_yaw.csv) · [动态下探](outputs/geometry/official_dynamic_recovered/summary.md) |
| 0.5 专家与采集 | 小型循环 PPO 训练 16 步并恢复至 32 步。1 次短评估、2 次限额采集，未获得成功专家样本。两条失败记录的 29 个数组与双路 RGB 均能回读。 | [训练](outputs/expert/checkpoint_32.json) · [采集回读](outputs/expert/readback.json) |
| 0.6 恢复轨迹 | 脚本使用尖端真值和预定的回撤时机，单个回合从孔口受阻退至孔外 4.66 mm，再插入 17.95 mm，连续 30 步严格成功。相同 seed 复跑一致。 | [曲线](outputs/wrench/recovery.png) · [七条轨迹](outputs/wrench/summary.csv) · [复跑](outputs/logs/repeat.log) |

实验不使用实机、MJLab 或下游模仿学习。官方基础 smoke 通过只代表基础装配环境能加载和步进。四视图与持物检查另使用官方 USB-A SB3 训练环境工厂。未改动 FINEST 源码、资产、官方测试、容差或成功阈值。

## 快速查看

从毕业设计根目录执行。桌面 Viewer 展示官方预抓持环境，可旋转视角，零动作回合结束后保留最后场景，关闭窗口退出。若要看重试过程，播放下方视频。

```bash
pixi install --locked -e finest
pixi run --locked -e finest finest-view
ffplay -autoexit 仿真搭建与数据生成/01_FINEST原生验证/outputs/wrench/recovery_annotated.mp4
pixi run --locked -e finest finest-check
```

`finest-check` 对本地已有轨迹作回读、单位载荷校验并重画曲线。输出均在 `outputs/`，已忽略以免提交视频、缓存与权重。新检出需先按下节生成对应产物。保留的脚本和文字报告可单独阅读。

## 验证命令与边界

[根目录 pixi.toml](../../pixi.toml) 使用独立的 finest feature，不继承实机或 CAD 环境。Python 3.11、NumPy 1.26.4、MuJoCo 3.4.0、torch 2.12.1+cpu（官方 Linux CP311 wheel）、SB3 与 sb3-contrib 2.9.0。为满足 torch 约束设置 setuptools<82。使用主机 EGL/GLFW 图形栈与 ffmpeg。输出目录、数据、模型及缓存通过 FINEST_*_ROOT 定位。禁用 W&B。原有默认环境离线回归 [82 项通过](outputs/logs/workspace-regression.log)，CAD 环境可导入 cadquery 2.8.0 和 trimesh 4.12.2。

从项目根目录进入子模块执行，按需选取。重新运行会更新同名仿真结果，专家脚本会拒绝覆盖既有训练目录。

```bash
cd FINEST
P="../仿真搭建与数据生成/01_FINEST原生验证"

# 复现官方 CPU 检查，已知 gear_insert 固定轨迹可能导致非零退出
pixi run --locked -e finest bash "$P/official.sh"
pixi run --locked -e finest python "$P/golden_check.py"

# 场景与几何
pixi run --locked -e finest python "$P/show_usb.py"
pixi run --locked -e finest python -m script.diagnose.diagnose_connector_geometry --asset-id usb_a_clearance_0p5mm_rect_fixture_rlscale1p5_v3 --depth-samples 19 --output-dir "$P/outputs/geometry/official_static"
pixi run --locked -e finest python "$P/geometry.py"
pixi run --locked -e finest python "$P/geometry.py" --dynamic

# 生成 7 条物理轨迹、回读、制作实测曲线与视频
pixi run --locked -e finest python "$P/verify_wrench.py"
pixi run --locked -e finest python "$P/summarize.py"
pixi run --locked -e finest python "$P/replay.py"

# 微型专家，仅首次运行
pixi run --locked -e finest bash "$P/expert_smoke.sh"
```

遇到的兼容性问题和处理方式：

- 官方 CI 失败的 gear_insert 固定轨迹在重复测试中可复现。切换 OpenBLAS 内核影响差异幅度，根因未确定。跳过项为可选 Flexiv 资产和 MJLab 检查。
- 官方动态扫描 CLI 在输出结果时给 Rich 传入不支持的 flush 参数。保留[原始报错](outputs/geometry/official_dynamic.log)，改由外部脚本串行调用同一 run_yaw_case。
- 官方采集默认 reset 覆盖只适用于 MJLab，本次 SB3 使用 null，沿用训练 reset。16 步采集上限本身短于 30 步稳定成功要求，验证对象仅是失败处理和数据完整性。
- Viewer 独立入口首次短测关闭窗口时出现 GLXBadContext。等待后台渲染线程退出后再结束进程，两次限时复测通过，见 [日志一](outputs/logs/viewer-only-1.log)、[日志二](outputs/logs/viewer-only-2.log)。

## 下一步决策与实物测量

建议先用同一简化夹具做水平任务，验证后再决定是否投入完整 FR5 建模和专家训练。原始任务的[朝下初始化](../../FINEST/envs/tasks/insertion/base.py#L1017)、[深度判据](../../FINEST/envs/tasks/insertion/base.py#L1193)、[姿态控制](../../FINEST/envs/tasks/insertion/base.py#L1713)和[采集动作索引](../../FINEST/benchmark/collection.py#L586)都有竖直任务假设。迁移时把深度、横向误差、角度、奖励及采样范围转到插孔坐标系。夹爪仍可向下，插头相对夹爪水平伸出，重力保持世界向下；不能整体旋转重力来代替。当前 FR5 可控制 XYZ 与 Rz，水平插接中的绕插头轴旋转还要评估是否靠夹具约束。前期沿用 insert_only，不引入抓取学习。

测量优先级如下。

1. **决定能否插入的尺寸**。插头外壳截面、壁厚、圆角或倒角，插孔内宽高、入口倒角、内部舌片相对位置及厚度、机械止挡和实际插到底的深度。区分有效孔口和外框装饰尺寸。原生几何放大 1.5 倍，18 mm 的仿真深度不能照搬。
2. **决定接触力矩的尺寸**。以两指夹持中心为基准记录插头尖端有符号的轴向伸出量，重复夹持几次得到范围；记录力传感器原点到夹持中心的三维偏移、轴向、指尖形状、夹持宽度、插头与尾线质量及线缆自然出线方向。突出长度先通过夹爪局部坐标下的相对安装位姿随机化。
3. **决定任务位姿与可视性的尺寸**。入口中心相对分线器和红架的三维坐标、孔口法向和舌片朝向、桌面高度、相邻口与立柱净空、相机镜头中心和朝向。相机支架视图使用 Y 向上，必须建立到机器人基座的变换。记录单位、测量基准与重复误差，避免将示意图的估计值当作真值。

本轮未做横向迁移、实物标定、摩擦辨识、长期训练或实际机器人控制。七条脚本轨迹是经过参数选择的演示，不代表随机成功率。要验证力反馈对恢复的因果贡献，后续需要相同分布下的有力/无力对照，并把仿真真值从策略输入中隔离。
