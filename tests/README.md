# 测试

- `test_evaluator.py`：评价器指标与协议。
- `test_model.py`：Krauss 参数读取与守卫。
- `test_existing_runs.py`：既有运行缺少车辆时必须判无效。
- `test_signal_metrics.py`：信号 7 项指标、静态冲突负例、非饱和周期门控、RTOR／全红边界及 v23 端到端评价绘图。

运行：`python -m unittest discover -s tests -v`。
