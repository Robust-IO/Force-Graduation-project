# 三相机 ChArUco 标定

**最新结果见[网页示教 21 组验收](网页手眼验收_20261230.md)。** 已完成本批采集，暂不追加。双腕手眼未通过，D405 到板的相对检查已通过，基座外参未确认。下一步应核查两腕共同偏航变化与机身局部图像漂移。

[22 组实机手眼验收](手眼实机验收_20261229.md)已完成。双腕内参和相对位姿可用于仿真，D405 已定位固定板。手眼到法兰、全局相机到基座仍未通过精度检查。

**2026-12-30 新增[往返复拍](往返复拍.md)**。只有 `repeatability --live` 在收到明确的 A 或 B 终端指令后会控制机械臂。以往的 `handeye`、`calibration-capture` 仍然只读，不要和复拍同时运行。

[8 组往返复拍验收](往返复拍验收_20261230.md)已完成。两端点各三次到访，双腕角点返回误差与原地重拍同量级。跨姿态的绝对标定仍待复核。

标定板采用 12 × 9 个格子、格边 15 mm、Marker 边 11.25 mm、`DICT_5X5_100`。棋盘内角点共 88 个，板尺寸由格子定义为 180 × 135 mm，不含白边。板应固定平整，采样时保持静止。程序使用 OpenCV 当前 ChArUco 图案，不开启 legacy pattern。预览显示的 ID 与实际板需要一致。

## 现场采样入口

**网页点动对照请先用 `pixi run --locked -e calibration handeye-web`**，按[网页采样说明](现场手眼标定.md)先存第一组，检查全板后采至 6～8 组并保留窗口。每组有三个时刻的三机图像和约一秒反馈。当前[参考 Tz 方向验收](../04_力传感器标定/Tz正反响应验收_20261230.md)同时发现末端加载期间腕部视觉有明显变化，拍照时请松手并等待停稳。原手眼入口保留供历史流程复现。

如需另做手眼采样，请使用[现场手眼标定说明](现场手眼标定.md)，把板固定，操作者用示教器改变法兰姿态。新命令一次记录双腕与全局画面，退出时一起求解。按 G 检查 D405 画面的四个图案角，按 S 记录，按 Q 退出。

```bash
pixi run --locked -e calibration handeye
```

只要至少一路腕相机有效，全局图也会保留。若 D405 标记太小或自动检测失败，见 [D405 固定板后备流程](D405固定板.md)。手眼模式下单独使用 1280×720 的 D405 全局流，其它模式默认统一为 640×480。后续 640×480 渲染只复用经核对的同一台 D405 光学外参，并保留 640×480 流的实际内参。

## 可以直接运行

在毕业设计根目录执行。环境依赖统一由根目录 `pixi.toml` 管理。

```bash
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_capture.py --list
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_capture.py --mode rigid
```

先关闭占用相机的看板直读模式、录制和 RealSense Viewer。同一硬件 RGB 流可能无法由两个程序同时打开。机器人反馈复用现有本机转发，有转发时不额外连接控制器。转发只支持一个订阅者，因此采样时也应关闭其它运动控制和反馈订阅程序。程序在工具 0、工件 0 下记录法兰位姿，任何其他配置会拒绝保存。

每台相机显示一个预览窗口。把窗口置于焦点，按 `S` 保存一组，按 `Q` 或 Esc 结束。预览里的 `STILL` 表示板角点在约半秒内稳定，`HOLD` 表示还需静止或可见角点不足。每次保存前让机器人和板静止至少一秒。最少 12 个非共线内角点才用于求解。

默认 640 × 480、30 FPS。保存 RGB 原图 PNG、各设备时间戳、SDK 序列号、ASIC 序列号、出厂内参和对应机器人反馈。默认数据目录为本文件夹下 `recordings/时间戳/`，自定义 `--output` 目录必须不存在。图片、`sample.json` 和已完成会话都不会覆盖。中途中断后仍可读取已经写完的 `sample_*/sample.json`。

| 名称 | 采集与仿真共用 ASIC 序列号 | 安装方式 |
| --- | --- | --- |
| camera_0 | 261443062945 | 第一台 D435i，腕部 |
| camera_1 | 261143060065 | 第二台 D435i，腕部 |
| camera_2 | 255323074186 | D405，全局 |

SDK 的 `serial_number` 与上述 ASIC 序列号不同，程序通过 `asic_serial_number` 匹配并使用 SDK 序列号打开设备。不能按枚举顺序认定前后相机。

## 补标全局 D405 时的摆板方式

实机只读探测发现，双腕相机在近距离可以识别板，D405 看桌面上的板时在 640 × 480 和 1280 × 720 下均未得到可用角点。此时还不能开始全局外参求解，增加重复照片不会补回缺失角点。

先让板面朝向 D405，移到其画面的中央和合适距离，让黑白格子清楚可分、整板占画面较大区域。保持板平整并避免金属夹具遮挡和反光。用下方短时探测确认 `max_charuco_corners` 至少达到 12，再检查预览里的 `STILL`。如果 640 × 480 看不清，可用 `--width 1280 --height 720` 重新探测，后续采样与使用内参须保持同一分辨率。

```bash
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_capture.py --cameras camera_2 --probe-seconds 5
```

可以先用 `--cameras camera_0 camera_1` 完成双腕手眼，等 D405 的板摆位合适后再补全局。后续补全局采用新的 `rigid` 会话，机械臂保持静止、移动板，采集已标腕部与 D405 的共视。腕部相机支架安装未变时可复用先前结果。

```bash
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_capture.py --mode handeye --cameras camera_0 camera_1
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_solve.py 双腕手眼会话目录
# 完成双腕手眼并改善 D405 可见性后，再采新的静止机器人共视会话
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_capture.py --mode rigid --cameras camera_0 camera_2
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_solve.py 新共视会话目录 --handeye 双腕手眼会话目录/calibration.json
```

若 camera_1 更容易与 D405 共视，将上面的 camera_0 换成 camera_1。需要三个相机串联时，仍可在同一静止机器人会话分两组建立连接。若始终不存在共视，可在手眼会话中让同一固定板分别被移动中的腕部和固定的 D405 看到。若这也无法实现，则需要经过测量的板到基座位姿、已知刚性多面标靶，或调整标定板大小与场景布置，当前脚本会保留缺失外参并报告原因。

## 三种采样条件

### 固定机器人，求相机相对外参

使用 `--mode rigid`。机器人从头到尾保持同一个位姿，手持标定板移动到不同位置和倾角。每个需要连接的相机对至少保存 15 组共同看到板且静止的样本，建议 20–30 组。其中至少 8 个板位姿需相差超过 5 mm 或 3°，固定板反复按键会被拒绝。

不要求三台相机同时看到板。例如先采 camera_0 与 camera_1 的共视，再采 camera_1 与 camera_2 的共视，保持同一个会话且机器人一直不动即可串联。每张可看到板的角点范围也可不同，ID 会建立同一块板的坐标对应。两台相机完全没有共视，也没有第三台提供连接时，该组外参不能由这种采样确定。

```bash
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_solve.py 仿真搭建与数据生成/03_相机标定/recordings/实际会话目录
```

结果存入会话内 `calibration.json`。`rigid` 只给出该机器人参考位姿下的相机相对变换及参考法兰位姿。它不能决定任意运动时的腕部安装外参，不能单独建立全局相机到基座的绝对关系。每次机器人移动，腕部和全局相机之间的相对关系也会变化。

### 求腕部手眼和全局到基座外参

使用 `--mode handeye`。先把板牢固固定到桌面或独立支座，在整个会话中保持不动。通过示教器由操作者改变机器人位姿，停稳后按 `S`。程序不移动机器人。

```bash
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_capture.py --mode handeye
```

两台腕部相机各需至少 15 组有效样本，建议 25–40 组，包含两个不平行方向的姿态变化。仅 XYZ 平移或只改变 Rz 会被明确拒绝。必须由操作者根据现场净空决定可行的倾斜角度，现有只控制 XYZ/Rz 的键盘程序无法完成充分激励。每台相机可以在不同组中看到板，所有组仍需来自同一块始终固定的板。

全局相机应在至少 15 组中看到同一块固定板。腕部求出的基座到板变换与全局相机测到的相机到板变换结合，得到 `T_base_camera`。如果全局相机看不到板，则保留腕部结果，并把全局外参标为缺失。若两台腕部估计的固定板位姿明显不一致，求解拒绝输出完整结果，需要检查板是否移动、机器人坐标和时间配对。

采样后求解命令同上。手眼以 OpenCV Park 方法初始化，固定内参并联合优化相机和板位姿。每第五组留出，检查固定板在基座下的一致性及预测重投影。

### 内参需要重估时

默认外参求解使用每个实际 RGB 流的出厂内参。可以先采 `--mode intrinsics`，机器人反馈不作为必要条件。每台相机保存至少 20 组、建议 25–40 组稳定照片，训练组需至少 12 个不同板位姿，让板覆盖画面中央和四周，并包含远近变化和两个方向的倾斜。

```bash
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_capture.py --mode intrinsics
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_solve.py 内参会话目录
pixi run --locked -e calibration python 仿真搭建与数据生成/03_相机标定/calibration_solve.py 外参会话目录 --intrinsics 内参会话目录/calibration.json
```

内参覆盖要求串号和分辨率完全一致。求解结果已有时，使用新的 `--output` 文件名。自估内参采用 OpenCV Brown 模型，出厂模型和原始 RGB 样本仍保存在原始会话中。D405 的 `inverse_brown_conrady` 按本机 RealSense SDK 2.59.2 的投影和反投影定义处理，不按名字猜测系数方向。PnP 先使用 SDK 归一化角点，验收再用 SDK 投影回原始像素。

## 验收和数据约定

- 每个板位姿的原始像素重投影 RMS 超过 1 px 时，记录排除原因。
- `rigid` 模式检查整个会话的机器人变化不超过 0.2 mm 和 0.1°。保存单组样本前另要求约半秒内变化不超过 0.1 mm 和 0.05°。
- 手眼会检查非平行旋转激励。训练和留出组的固定板位姿最大偏差分别要求不超过 3 mm、1°。相机共视和图闭环也使用这个门槛。
- 这些门槛用于发现明显错误。通过后仍标为 `candidate_requires_physical_validation`，不能宣称已经满足 USB 单边约 0.2 mm 的接触间隙精度。
- 正式采集前需另取未参与求解的孔口附近板位姿，检查三机重投影与已知三维距离，并检查姿态变化时的基座定位一致性。相机支架再次调整后应重做外参。

`T_parent_child` 是 4 × 4 齐次矩阵，列向量，平移米。相机采用 OpenCV 光学坐标，X 向图像右、Y 向下、Z 向前。机器人读取绝对基座位姿，欧拉角按 `Rz @ Ry @ Rx` 转换，不使用键盘界面显示的相对实验角。`T_base_tool` 中 tool 是工具 0 对应法兰。

输出的 `cameras` 是以 `camera_0/1/2` 为键的字典，每个条目包含 `serial`、`sdk_serial`、`image_size=[width,height]`、3 × 3 `K`、`D`、`distortion_model` 和 `status`。腕部成功时提供 `T_tool_camera`，全局成功时提供 `T_base_camera`，只有相对外参时提供 `T_reference_camera` 及参考相机名。缺失变换不会填入单位矩阵伪装完成。

采样使用独立设备时钟，保存时检查主机收帧间隔，并要求场景静止。这些样本适用于静态标定，不能用于测量动态帧同步误差或替代正式数据采集的时间对齐。

## 离线验证

```bash
pixi run --locked -e calibration python -B 仿真搭建与数据生成/03_相机标定/test_calibration.py
```

合成检查覆盖已知手眼真值恢复、仅平移与单轴旋转拒绝、留出组板移动拒绝、D405 SDK 全画幅投影闭环、ChArUco 图案识别、内参恢复、三机无需共同可见的连接、机器人静止检查及文件不覆盖。它们不等于真实标定验收。

实现依据为 [OpenCV ChArUco 标定](https://docs.opencv.org/4.x/da/d13/tutorial_aruco_calibration.html)、[OpenCV 手眼变换约定](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) 和 [本机 SDK 对应 RealSense 投影实现](https://github.com/IntelRealSense/librealsense/blob/e535e2445cfd00c31f67761ec13e0f99cb31c2dc/src/rs.cpp#L4455-L4553)。
