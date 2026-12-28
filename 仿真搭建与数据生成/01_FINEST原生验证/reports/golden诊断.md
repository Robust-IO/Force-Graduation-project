# 官方固定轨迹 Golden 测试诊断

官方完整 pytest 的失败点为 `gear_insert.reset_observation.critic`。原测试按任务顺序执行并在首次断言失败时退出，因而会遮蔽后面的 gear_assembly。独立脚本 `golden_check.py` 使用同一官方 fixture、seed=20260723、四个固定动作、profile，以及官方比较器原有的 rtol=atol=1e-6，对所有任务的 reset 和全部动作逐项检查。没有修改 fixture、上游测试、FINEST 代码或安装版本。

| 任务 | 默认 | Haswell core | Prescott core |
|---|---|---|---|
| regular_insert | 通过 | 通过 | 通过 |
| connector_insert / USB-A | 通过 | 通过 | 通过 |
| charger_insert | 通过 | 通过 | 通过 |
| gear_insert | 失败 | 失败 | 失败 |
| gear_assembly | 通过 | 通过 | 通过 |

结果记录位于 `outputs/logs/golden_default.log`、`golden_repeat.log`、`golden_haswell.log`、`golden_prescott.log`。默认设置独立运行两次，全部差异项和差值完全相同，当前没有观察到随机漂移。

默认 gear_insert reset critic 有 8/71 个元素不满足容差，最大绝对差 4.1633844e-5。索引 33/34、36/37、39～42 对应 held_pos、held_pos_rel_fixed 和 held_quat，因此误差首先显现在夹持齿轮的位姿。policy 中的相位 sin/cos 两项最大差 5.9249997e-4。gear_insert 总计有 116 个叶字段不匹配，包含 reset 与四步后的位姿相关指标、奖励和相位。其他四类任务全部通过。

设置 `OPENBLAS_CORETYPE=Haswell` 后，失败任务集合没有变化，但 gear_insert 的不匹配字段减少到 95 个，reset critic 最大差降为 1.7459504e-5。Prescott 与默认结果一致。此对照证明 CPU 数值实现路径会影响这一测试的结果，但不足以确定 fixture 生成时的平台或断言容差应被放宽。

当前环境为 NumPy 1.26.4、SciPy 1.17.1、MuJoCo 3.4.0。fixture 只明确记录 MuJoCo 3.4.0，未记录 NumPy、SciPy 或 CPU kernel。reset 过程中 `envs/tasks/insertion/base.py:1033` 设置物体抓持位姿后执行 `_close_gripper_and_settle()`，该函数在同文件 839 行执行接触动力学步进；持物位姿随后用于 critic 与相位观测。已有证据与接触收敛中的微小数值差异被齿轮相位放大相符，尚未定位到单个底层运算。

复现命令需在 FINEST 根目录运行：

```bash
pixi run --locked -e finest python ../仿真搭建与数据生成/01_FINEST原生验证/golden_check.py
OPENBLAS_CORETYPE=Haswell pixi run --locked -e finest python ../仿真搭建与数据生成/01_FINEST原生验证/golden_check.py
```

本次诊断不能将官方测试结果改写为全通过。USB-A 原生验证没有被此 gear-only golden 差异阻塞，但齿轮任务精确重现仍有未解差异。
