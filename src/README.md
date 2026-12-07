# 代码与模型源文件

按阶段分开，参考 `calib_project_v1` 与 `sim-agent` 的技能划分：

| 目录 | 阶段 | 内容 |
| --- | --- | --- |
| `reconstruction/network/` | 场景重建 | 构网脚本，输入配置见 [configs/network](../configs/network) |
| `reconstruction/signal/` | 场景重建 | 历史信号证据、候选推断、原录像核验 |
| `reconstruction/demand/` | 场景重建 | 初始车辆与入口需求注入（TraCI） |
| `simulation/` | 仿真执行 | 对比视频的 SUMO 运行与渲染 |
| `calibration/` | 标定 | 固定评价器、单次运行与参数搜索 |
| `utils/` | 维护 | 结果索引生成 |

实验脚本见 [experiments](../experiments)，测试见 [tests](../tests)，输出见[结果总览](../outputs/index.html)。
