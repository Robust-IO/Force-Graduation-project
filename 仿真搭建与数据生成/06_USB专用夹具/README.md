# EPG40 上的 USB-A 固定夹具

**FDM-01 供台面试装。** 先打印一张孔距片、两片同形定位盒。暂缓打印侧架，等四孔、可拆延长指、红壳配合及线尾都通过检查后再印。没有进行实体拆装、打印或机器人运动。

[完整试装包](outputs/USB-A_FDM-01_试装包.zip) · [A4 孔距图与核对单](outputs/FDM-01_试装核对单.pdf) · [离线三维预览](outputs/preview.html) · [试装说明及紧固件清单](试装说明.md) · [装配 STEP](outputs/FDM-01/assembly_reference_only.step)

[完整接近与重试](outputs/data/home_retry/index.html) · [8 个仿真对照案例](outputs/data/suite/index.html) · [两次 128 实机对照](../../真实数据采集/128力码插接对照_20261230.md) · [力矩诊断](../04_力传感器标定/128通道复核_20261230.md)

![机身固定侧架与 USB 定位盒](outputs/assembly.png)

## 这版如何固定

黑色延长指按可拆处理，留下 EPG40 本体和滑块。载荷经过无出线侧 4 个固定螺孔、带斜撑的侧架和上下分体盒传到红壳。螺钉不会把两只滑块连接在一起。前后两处软垫支撑上下表面，后挡承受向前插入时的反力，前唇限制向前窜出。装入后无需反复开合夹爪。若黑指不可单独拆，保留半盒试配结果，重新测固定面和延长指外形后再改侧架。

| 先后顺序 | 模型 | 数量 |
|---|---|---:|
| 1 | [00 孔距片](outputs/FDM-01/00_hole_gauge_x1.stl) | 1 |
| 2 | [01 上下共用半盒](outputs/FDM-01/01_pocket_x2.stl) | 2 |
| 3 | [02 机身侧架](outputs/FDM-01/02_bracket_x1.stl) | 1 |

[定位盒内部](outputs/interior.png) · [爆炸图](outputs/exploded.png) · [打印朝向](outputs/print.png) · [几何检查明细](outputs/FDM-01/checks.json)

**最紧的两处配合**。金属长 12 mm，前唇厚 0.8 mm，盒前端至尖端约 11.05 mm。按分线器外面板起算，插深 10.5 mm 时剩下 0.55 mm。如果插深的参照面是内缩约 1.5 mm 的金属口，当前设计可能提前碰到面板。其次，胶带区按厚 6.2 mm、合盒腔高 6.8 mm 建模，上下各 0.30 mm 的压后垫厚只能填满间隙。需要按打印实测选垫，让两半贴合且插头没有可见俯仰、偏摆或前后窜动。打印强度和压紧效果未测。

## 机械几何与视角

- 对照 EPG40-050 Rev B 图纸和本机对应 STEP 的圆柱面，固定面 X=−25 mm，四孔的 Y=±12 mm、Z=57/92 mm。保留旧握持坐标，+Y 插入、+Z 朝腕部。USB 中心下移 8 mm，尖端为 (0, 18.75, −8) mm。原法兰到握持框架的 162 mm 保持不变。机械臂工具 0 设置未改，不能将这些数值直接当作实机 TCP。
- 3 个打印 STL 各为单一封闭正体，床面为 0。STEP 均能读回。相对本机 EPG STEP 静态滑块位置，分别向两侧额外扩 20 mm 做保守包络，最小余隙为 1.50 mm。与本机腕架 STEP 的最小距离为 31.60 mm。这里不包含软线缆、螺丝刀、打印变形或现场装配误差。
- 32 个碰撞盒覆盖外露打印件和紧固件，保留前窗和线尾槽。把三个插口连同面板按实体封死，仅对夹具检验轴向扫掠，排除应当进孔的 USB。名义间隙三个孔均为 0.55 mm。另做绕尖端俯仰和偏航各 ±1°、最坏额外推进 0.15 mm 的区间估计，夹具对面板净空下界约 0.128 mm。这个结果不能保证插头也能以该角度进孔，未包含实际公差。
- [模拟视角对照](outputs/visibility.json)使用相同中孔、距面板 8 mm 的直插起点，按去除额外边框后的 640 × 480 理想针孔分割计数。双叉横梁原位方案的后腕可见金属 631 像素、目标孔舌片等内部件 0 像素。单侧支撑加下移 8 mm 后分别为 972、411。前腕金属从 4,962 降至 4,523。采用后一版以便后腕分辨接近位置，尚需对应实拍。三路传感器保留遮挡，仅人工剖视隐藏夹具。
- 用打印件有效密度 0.85 g/cm³、垫片 1.1 g/cm³、简化钢件 7.85 g/cm³ 估得总质量 80.28 g，质心在 grip 中约 (−34.65, −1.71, 44.57) mm。该数值不含 USB、机身与尾线，未扣除拆下的旧指。场景把 0.86 kg 估计下游本体、夹具和 0.006 kg USB 各计一次。实物重量与惯量必须重测。

## FINEST 离线验收

固定配置 `mount=fixture`。不保留黑指、夹指关节和自由插头。USB 和定位盒属于六维力测点下游的刚性装配。每回合从固定状态开始，学习动作只包括 XYZ 和偏航。轨迹正常结束条件是稳定就位，未加入上抬分离或抓取动作。若实物目标变成“插头留在孔内而机械臂离开”，需要增设释放机构。现有刚性夹具需要在退出承载与路径核对后沿轴线收回。

| 指定案例 | 输入或条件 | 重试 | 终点深度 mm | 8 ms 平均合力峰值 N | 结果 |
|---|---|---:|---:|---:|---|
| direct | 直插 | 0 | 10.500 | 2.27 | 成功 |
| adjust | 偏 0.32 mm，轴向力 | 1 | 10.500 | 3.74 | 成功 |
| retry | 偏 0.92 mm，轴向力 | 5 | 10.500 | 7.50 | 成功 |
| retry_moment | 同起点，仿真力矩辅助 | 3 | 10.500 | 6.97 | 成功 |
| left | 偏 −0.92 mm，仿真力矩辅助 | 3 | 10.500 | 6.97 | 成功 |
| blocked | 偏 0.92 mm，直接前推 | 0 | −0.001 | 11.03 | 力限停止 |
| height | 高 0.40 mm | 0 | 1.498 | 10.48 | 力限停止 |
| yaw | 偏航 4° | 0 | 7.229 | 11.73 | 力限停止 |

另有 [从起点接近的 23.688 秒完整示例](outputs/data/home_retry/0000000_axial/rgb/overview.mp4)，轴向力辅助，初始横向偏差 0.92 mm，回撤 5 次，最终稳定就位 256 ms。基座和工装采用既有估计。以上均为预设脚本案例，不能用 5/8 报策略成功率。8 ms 窗均值阈值为仿真终止条件，越过后终止，不是瞬时力硬上限，实际单步峰值另存于 [episodes.csv](outputs/data/suite/episodes.csv)。

[固定组回放校验](outputs/data/suite/audit.json)和[完整接近校验](outputs/data/home_retry/audit.json)共 51,880 个物理步、每视角 1,561 帧、36 个视频文件。仅恢复首帧并顺序施加已存命令，位置与六维力复算通过。另对 [1,303 条策略观测](outputs/data/reader_checks.json)核对三路 RGB 的原始时刻和物理时刻均不晚于决策时刻、四维动作、开度无效标志及夹具连接。故意延长上唇造成的碰撞被识别为障碍。没有进行训练或实机回放。

物理 1 kHz、伺服 125 Hz、策略 25 Hz、三相机各 30 Hz。开度为兼容旧输入长度保留数值 0，`gripper_valid=false`、`bilateral_grasp=false`、`fixture_locked=true`。不能把这个零作为真实闭合开度。固定模式只允许 12 mm 金属本体和当前朝向。旧的 12–20 mm 凸出随机化与反插仅留在裸持模式。后续用装拆后测得的坐标误差来建模夹具重复性。

仿真成功案例最后 250 ms 的去基线合力模均值约 1.25 N。裸持实机第二条在 15–22.5 s 的参考力增量模均值约 4.59 N。装配、参考原点、基线、观测窗口与接触顺应性都不同，不能据此按比例放大仿真力。建议固定实物后补同一装配的对照数据。原始 Tz 仍重复，优先用轴向力对照，仿真的力矩辅助只作研究参考。

## 复现

在毕业设计根目录执行。仿真不需要连接机械臂。构建会重写本版派生的 CAD 及仿真资产，已有回合不会随之修改。预览依赖已有的本地 Three.js 及许可，若原厂 STEP 缺失则在 checks.json 明示跳过对应核查。只需要运行 FINEST 时可以直接用现有资产，跳过 CAD 构建。打印请用试装包的毫米文件，FINEST 里的渲染网格以米计。

```bash
pixi run --locked -e cad fr5-fixture-cad
pixi run --locked -e finest fr5-test

OUT="$PWD/仿真搭建与数据生成/06_USB专用夹具/outputs"
BATCH="$OUT/manual/$(date +%Y%m%d_%H%M%S)"
pixi run --locked -e finest fr5-fixture-collect --case retry --from-home --output "$BATCH"
pixi run --locked -e finest fr5-render "$BATCH" --resume
pixi run --locked -e finest fr5-check "$BATCH" --require-rgb
pixi run --locked -e finest fr5-report "$BATCH"
xdg-open "$BATCH/index.html"
```

近孔八例用 `--case suite` 替换 `--case retry --from-home`。不带 fixture 的旧 `fr5-collect` 继续生成裸持对照。使用训练接口时选 `FINEST/config/fr5_horizontal_usb_a/sb3/fixture/` 下的独立配置，旧权重、裸持成功标签与夹具回合分开。

## 版本复原

本机已经包含改动。新补丁 [FINEST-bbdb5e2-fixture.patch.gz](FINEST-bbdb5e2-fixture.patch.gz) 是包含 05 与本轮工作的完整快照，不能叠加旧补丁。仅面向未修改的 FINEST 子模块 `bbdb5e2bd195f8e58ed43138a3cea207394fc19c`。已在临时干净副本验证应用并逐字节核对 72 个文件，复测 75 项通过、2 项本机专用数据检查跳过。没有厂商 STEP 的情况下仍能生成夹具视图和重试回合。补丁包含既有模拟起点与相机参数，分享前注意实验室信息。

```bash
PATCH="仿真搭建与数据生成/06_USB专用夹具/FINEST-bbdb5e2-fixture.patch.gz"
gzip -dc "$PATCH" | git -C FINEST apply --check -
gzip -dc "$PATCH" | git -C FINEST apply -
```
