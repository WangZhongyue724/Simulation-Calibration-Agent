# 需求与初始状态

`build_four_approaches.py` 生成并联跑南、北、西、东四个进口的交通需求。输入提取、逐车核对和复现命令见[四进口场景](../../../outputs/experiments/four_approaches/sim/README.md)。

`initialize_observed.py` 写入车辆状态并读取 SUMO 实际插入结果。车辆进入仿真后由 SUMO 控制。原南进口 101 辆的固定评价流程仍从 `python src/calibration/run.py --scenario rsm --seed 42` 运行。
