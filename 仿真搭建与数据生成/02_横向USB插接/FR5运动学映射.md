# FR5 离线运动学映射

`fr5_kinematics.py` 把横向场景中的法兰轨迹映射到一个明确给定的 FR5 基座坐标系，并预测六轴关节角。输出始终是离线预测，当前演示的场景到基座关系使用假设锚点。程序不连接机器人，也不提供发送指令的路径。

它复用 `机械臂运动控制/internal/fr5_prediction.py` 中的解析逆解。为使这个模块只依赖 Python 数学库，将原先位于 `servo_joint.py` 的 `wrap` 和 `numbers` 原样移到 `fr5_prediction.py`，`servo_joint.py` 通过导入保持原来的名称与行为。逆解计算没有修改。

输入是 `episodes.py` 保存的单个回合目录，或者其中的 `control.zarr`。`episode.json` 提供这次回合冻结的尺寸，Zarr 的 `data/eef_pos` 是场景世界中的法兰中心，单位米。`data/eef_quat_wxyz` 描述正立仿真手腕的偏航，零姿态为单位四元数。`data/timestamp` 是该回合的秒时间戳。

必须明确给出两个条件。

1. 某个仿真样本对应的 FR5 工具 0 基座位姿，使用 mm、deg。这个对应可以是演示假设，也可以来自另外完成的测量，但必须注明来源。
2. 场景世界 +Y 插入方向在 FR5 基座 XY 平面中的指向。它不自动等于机器人 Rz，也不能由一张相机图片确定。

示例采用先前保存的机器人起点数值作为**假设对应**，并人为设定场景插入方向为基座 +X。没有证据证明该仿真第一帧与这个实机起点是同一个物理位置，这个演示不构成场景标定。

```bash
pixi run --locked -e finest python 仿真搭建与数据生成/02_横向USB插接/fr5_kinematics.py \
  仿真搭建与数据生成/02_横向USB插接/outputs/validated/retry \
  --output 仿真搭建与数据生成/02_横向USB插接/outputs/validated/retry/fr5_assumed \
  --tcp -455.2755432128906 17.081096649169922 356.3875427246094 180 0 136.5 \
  --insertion-direction 1 0 --anchor-kind assumed
```

该输出目录已经生成。重复运行需使用新的 `--output` 目录，程序拒绝覆盖。`--anchor-sample` 默认 0，允许指定别的样本。只有确实测量了锚点和插入方向时才应改为 `--anchor-kind measured`，结果仍标为 `manual_anchor_unvalidated`，等待独立场景配准验收。

输出包含两个文件。

| 文件 | 内容 |
| --- | --- |
| `registration.json` | `T_base_world`、`T_stage_tool`、锚点、方向、尺寸、来源、状态、适用假设及正解回算误差 |
| `kinematics.npz` | `timestamp`、`joint_positions_deg`、`joint_positions_rad`、`tcp_pose_mm_deg`、逐帧 `T_base_tool` |

齐次矩阵使用列向量，平移单位米。`T_parent_child` 把 child 坐标转入 parent。场景 world 的 +X 为面向插孔时右方、+Y 朝孔内、+Z 向上。stage 原点在夹持中心，其动态姿态来自 `eef_quat_wxyz`。

法兰位于 stage 局部 +Z。当前回合中高度为 `plate_to_grip + plate + sum(sensor_slices) = 130 + 4 + 28 = 162 mm`，这个安装高度包含估计值。解析映射不把它当成实测工具标定。

对渲染器可使用以下组合。

```python
# eef_pos 是法兰中心，不能直接作为 stage 原点。
T_world_stage[:3, 3] = eef_pos - R_world_stage @ [0, 0, flange_height_m]
T_base_tool = T_base_world @ T_world_stage @ T_stage_tool
T_world_wrist_camera = T_world_stage @ T_stage_tool @ T_tool_camera
T_world_global_camera = numpy.linalg.inv(T_base_world) @ T_base_camera
```

`T_stage_tool` 的旋转由锚点的实际 Rz、场景偏航和显式插入方向联合计算，通常含有固定绕 Z 的安装偏移，不固定假设为单独 `Rx(π)`。同一回合的相机变换必须使用相同的 `registration.json`。

当前解析分支仅适用于工具 0、Rx=±180°、Ry=0°、同一肘部构型和绕世界 Z 的偏航。程序拒绝未归一化四元数、倾斜、无效时间戳、不可达锚点和明显关节分支跳变。它没有真实软限位、完整机器人碰撞、动力学和控制器逆解验证，不能据此推断轨迹可在实机执行。世界 Z 与基座 Z 平行也是显式假设。

正解采用[法奥 FR5 标准 DH 参数表 2.4-5](https://fairino-doc-zhs.readthedocs.io/3.9.2/CobotsManual/robot_brief_introduction.html#id5)，与解析逆解独立计算。711 帧假设示例的最大回算位置误差约 `1.08e-12 mm`、角度误差约 `1.21e-6°`。这个数值说明公式和坐标组合一致，不能证明真实机器人或相机外参同样准确。

```bash
pixi run --locked -e finest python -B 仿真搭建与数据生成/02_横向USB插接/test_fr5_kinematics.py
pixi run --locked test
```

6 项新离线测试通过，涵盖已存机器人起点的关节预测、标准 DH 回算、非零场景偏航下的矩阵组合、四元数符号、输入拒绝、导出不修改输入和无通信模块导入。现有 179 项实机控制离线回归最终全部通过。首次全量运行有一个 GTK 定时预演断言失败，该项单独重跑以及后续全量重跑通过，定时测试仍有调度敏感性。
