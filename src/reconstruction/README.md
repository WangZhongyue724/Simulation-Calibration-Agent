# 场景重建

只负责把真实观测变成可复查的候选场景，不做行为参数标定。

- `network/`：历史路网几何重建脚本，SUMO 配置见 [configs/network](../../configs/network)。
- `signal/`：历史信号证据与候选推断（`audit_signal.py`、`select_real_sources.py`、`evidence_search/`）。
- `demand/`：初始车辆与入口需求注入（`initialize_observed.py`）。
- [早期南进口场景](../../outputs/archive/south_only/sim/README.md)包含 90 秒假设信号和 RSM 约束候选的运行记录。

信号候选与推断结果不是历史真值；正式验收仍需独立核验。
