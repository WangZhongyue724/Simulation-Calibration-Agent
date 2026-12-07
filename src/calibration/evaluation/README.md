# 固定评价器

## J2 六阶段只读评价

`protocol.json` 固定 J2 六阶段口径，保留现有四进口的三项主目标、权重和尺度。使用已完成的运行目录作为输入，每次写入新的独立目录。

```powershell
python src/calibration/evaluation/evaluator.py --run outputs/experiments/j2_west_garage/sim/l12_42 --output outputs/evaluation_validation/my_run
python src/calibration/evaluation/visualizer.py metrics --summary outputs/evaluation_validation/my_run/eval_summary.json --output outputs/evaluation_validation/my_plots
python src/calibration/evaluation/visualizer.py keyframes --summary outputs/evaluation_validation/my_run/eval_summary.json --include-context --output outputs/evaluation_validation/my_frames
```

`eval_summary.json` 是判定来源。硬门禁失败时，总分为 `null`，诊断指标仍保留。共同可观测区间配对率用于门禁，全实测生命周期配对率及各类缺配单列。边界内注入时刻作为代理值单列。北左转队列、累计放行、轨迹配对、周期过线和疑似红灯事件均有对应 CSV。评价器保存关键帧样本，绘图模块只消费输出清单和已校验的 CSV。

阶段 3 的信号 7 项指标写入 `stages["3_signal_timing_inference"]["extended_metrics"]`。前 3 项可独立静态预检，后 4 项使用实测与仿真过线时刻：

```powershell
python -m src.calibration.evaluation.signal_metrics --net <net.xml> --tll <tll.xml> --ref configs/calibration/j2_signal_reference.json --output outputs/evaluation_validation/<name>/static_preflight.json
python -m src.calibration.evaluation.plot_signal_metrics --summary outputs/evaluation_validation/<name>/eval_summary.json --output outputs/evaluation_validation/<name>
```

`--strict-signal-gates` 将互斥相位冲突、车道映射、仿真非右转红灯进入及有效周期同步偏差纳入阶段 3 硬门禁；默认关闭以保持冻结协议 v1 兼容。`signal_timing_metrics.json` 由绘图脚本与 4 张分图及 2×2 组合图一起生成。

配对复核通过 `verifier.py --baseline <JSON...> --candidate <JSON...> --output <new.json> --ledger <JSONL>` 执行。必须使用同一协议、观测和种子。独立检验可传 `--holdout-baseline` 与 `--holdout-candidate`，留出协议需冻结不同且不重叠的观测窗口。

第 23 版是经批准的开发期结构基线。搜索配置按种子固定基线摘要、路网和目标车道映射哈希，并沿用北口排队插入、西口安全插入及初始车道规则。最终独立观测留出保持封存。

```powershell
python src/calibration/param_search.py --dry-run --output outputs/evaluation_validation/my_search_plan
python src/calibration/param_search.py --reproduce --output outputs/evaluation_validation/my_reproduction
python src/calibration/param_search.py --sweep --reproduction outputs/evaluation_validation/my_reproduction --output outputs/evaluation_validation/my_endpoint_sweep
```

端点扫描仅在三个冻结种子的默认参数复现均达到逐项零差异后启动。端点试验各只改变一种客车跟驰参数，保留独立的运行目录和评价摘要。

经过范围审批后，`python src/calibration/param_search.py --bo --output outputs/evaluation_validation/my_gp_bo` 从已核验的开发期运行热启动，在配置范围内以三个匹配种子的平均加权分进行 GP-EI 搜索。硬门禁失败的候选保留诊断并从 GP 训练数据排除，最终从通过开发期配对检查的候选中锁定最低平均分。搜索循环不绘图，独立留出评价在锁参后单独进行。

## 原有评价入口

- `evaluate.py`：统一指标提取、运行有效性检查、`--compare-existing`。
- `plots.py`：六组实测／仿真对比图与 HTML 报告。
- [protocol.json](../../../configs/calibration/protocol.json)：固定评价协议（车辆集合、出口断面、指标定义）。

协议和权重未正式批准前，指标只能作为诊断，不能宣称完整路口标定成功。

## 四进口共享接道版标定

`src/calibration/j2_evaluator.py` 提供 `evaluate(parameters, seed)`。传入参数字典和协议规定的种子，返回 `valid`、`objective`、`metrics`、`diagnostics`、`logs` 和运行目录。参数字典省略的值使用协议中的默认值。每次仿真生成独立的运行目录，失败运行记录原因并返回空目标值。

从项目根目录运行。

```powershell
python src/calibration/j2_evaluator.py --seed 42 --parameters '{"tau": 1.2, "lcStrategic": 1.0}'
python src/calibration/j2_search.py --bo-steps 4
python src/calibration/j2_comparison_video.py
```

固定评价协议为 [j2_calibration_protocol.json](../../../configs/calibration/j2_calibration_protocol.json)。搜索先扫描 `tau` 与 `lcStrategic` 的边界，再用 Matérn 5/2 高斯过程和期望改进提议候选。种子 42 用于搜索，43、44 用于复核。保留候选需要新增种子的平均目标更低、全部三种子的平均目标更低，并且北左转 ≥70 秒车辆数的三种子均值不增加。首轮结果见 [四进口首轮标定报告](../../../outputs/experiments/j2_calibration/eval/report.md)。

当前评价接口使用 v2 修订场景，搜索输出位于 `outputs/experiments/j2_calibration_v2/eval`。首轮报告对应 [v1 协议](../../../configs/calibration/j2_calibration_protocol_v1.json)。修订内容和三种子结果见 [四进口复核与修订](../../../outputs/archive/j2_repairs/eval/report.md)。复跑修订场景请使用独立输出目录，供评价器锁定的原始参考文件保留在协议所列目录。

## 扩展路网指标

静态预检可直接读取已统一坐标的观测 CSV。若同目录有车队表和路线 XML，会自动读取。也可用 `--cohort` 与 `--routes` 指定。

~~~powershell
python -m src.calibration.evaluation.network_metrics --net <net.xml> --obs <observations.csv> --ref configs/calibration/j2_network_reference.json
~~~

完整评价将七项指标与干线预留写入阶段 1 的 `extended_metrics`。默认参考文件为 `configs/calibration/j2_network_reference.json`。参考文件缺失时仍可进行基于路网和轨迹的观测，无法核实的参考值报告为 `null`。`--strict-network-gates` 默认关闭，启用后要求参考断面车道数全部匹配、所有已声明路线在车道级可达，并拦截有可比排队证据的持续连接净空档。若全网没有可比队列，则严格模式拦截。未发生可比队列的单条连接仍列出且标记为不可核实。

横向残差只对在已配置进口覆盖范围内的观测点统计。停车线区分外部配准参考、模型代理和实测红灯队首 P10。只有用参考文件登记实测红灯时间窗后才应用 P10。内部连接以同一时刻、同车对的纵向投影净距比较排队断层，同时输出独立于停车阈值的物理净距。排队列数使用观测车道标签和仿真原生车道，在候选相位共同红灯且实测至少两辆排队的采样点上比较。峰值匹配和逐采样点匹配率均提供。

扩展结果提供参考 SHA-256 和严格模式标记。v1 协议、默认硬门禁与计分口径保持原样。Agent 优先展示异常连接、不可达路线和高横向残差证据。

### 历史停车线复核（路网参考 v2）

当前参考 `configs/calibration/j2_network_reference.json` 将历史划定线作为固定基准，在各进口 `historical_line_validation` 中输出首车停位。只接收有历史配准依据的线和经核验的实测红灯窗口。北、南、东口代理线继续报告模型几何一致性；缺少相应证据时，首车指标为 `pending`。

样本按进口、实测车道和红灯周期采集，每周期每道最多一辆。选前方没有其他可见同道车辆、在红灯期连续低于或等于 0.5 m/s 至少 1 秒的队首，取停稳事件末尾 0.5 秒的车头到历史划定线的距离中位数。短暂观察延伸至红灯结束后最多 2 秒。右转和首次观测即在断面内部的车辆不作为有效首车。距离按进口行驶方向量取，线前为正，越线为负。

每车道至少 5 个有效周期。绝对偏差中位数 ≤1.0 m 且 P90 ≤1.5 m 为通过，超限进入复核。多周期越线方向一致并有足够车道佐证时，报告仅供复核的候选线。上游停位超限先核查停车留距。候选线需用其他周期验证，评价器不会覆盖历史划定线或 SUMO 路网。

阈值只用于扩展诊断，冻结 v1 的 0.25 m 几何门禁、目标函数和独立留出协议沿用原设置。需要重绘以旧参考生成的归档图时，可显式传入 `--ref configs/calibration/j2_network_reference_v1.json`。
