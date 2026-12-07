# `sim-agent-main` 交通仿真标定 Agent 操作空间完整整理

> **核对依据**：`sim-agent-main` 仓库内 `docs/tutorial.html`、`docs/protocols/agent_protocol.json`、`docs/tools/TOOL_GROUPS.md`、`docs/tools/SCENE_PIPELINE.md`、`docs/tools/CALIBRATION_PIPELINE.md`、`.claude/skills/scenario-reconstruction/SKILL.md`、`.claude/skills/calibration/SKILL.md`、`docs/tools/PARAMETER_MANAGEMENT_2026-11-03.md`、`scenarios/junction2-bo-experiment.json` 与 `outputs/parameter_tools_20261103_201749/audit/parameter_space_draft.json`。
> **体系架构**：共注册 **29 个工具入口**（5 个场景重建组合入口 + 3 个标定组合入口 + 21 个底层入口），严格执行 **“外层结构/控制重建与内层连续行为参数 BO 分离”** 的分层闭环。

---

## 一、全局操作空间总览

| 阶段 | 组合入口 | 操作空间性质（可调内容） | 核心边界与守卫原则 |
| --- | --- | --- | --- |
| **1. 数据准备** | `scene-prepare` | 时段窗口、字段与单位映射、坐标系 | 固定输入契约，严格隔离最终留出集 |
| **2. 路网与匹配** | `scene-geometry` | 历史路网补丁、停车线、车道映射、地图匹配参数 | 有历史证据才可修补，不静默覆盖旧版 |
| **3. 需求与信号** | `scene-traffic` | 入口/研究边界、初始状态、信号候选搜索与方案选择 | 推断量与给定输入分离，严禁读取信号真值 |
| **4. 运行与修复** | `scene-run` → `scene-verify` | 仿真步长/种子、核验范围、基于 `repair_plan` 的单因素隔离试验 | 一轮只改一个因素，不通过即回退 |
| **5. 行为标定** | `calibration-prepare` → `calibration-optimize` → `calibration-validate` | 批准的连续行为参数空间、指标预筛选与冻结、GP-BO 搜索预算与超参、开发验证阈值 | 场景与评价器冻结后，仅调连续行为参数 |

---

## 二、阶段 1–2：数据准备与路网重建的操作空间

### 1. 数据准备与坐标对齐（`validate-spec` / `audit-observations` / `align-coordinates`）

* **时间窗口与支持窗**：
  * `window`：`{start_s, end_s, purpose}`，`purpose` 仅允许 `calibration` 或 `development`（最终留出集在搜索期间禁止访问）。
  * `support_window`（可选）：必须包含响应 `window`（例如 60 秒支持窗用于建立路线与边界证据，30 秒响应窗用于评价）。
* **字段与单位映射**：
  * `columns`、`scales`、`derive_ngsim_recording_id`（必须使用 `recording_id + vehicle_id` 复合身份，不能单独用 `vehicle_id`）。
  * `expected_step_s`：采样步长，默认 `0.1` 秒。
* **坐标系对齐**：
  * `source_crs`：`sumo` 或 `pyproj` 可识别的 CRS（如 `EPSG:2229`）；非 `sumo` 坐标系先按 `scales` 转换单位，再做 CRS 变换并叠加 SUMO `netOffset`。

### 2. 路网重建与审计（`import-or-patch-network` / `audit-network`）

* **路网来源与历史修补**：
  * `format`：`osm`（调用 `netconvert` 转换）或 `sumo`（仅允许原始 OSM 派生网络，禁止导入他人已完成或已标定的网络）。
  * `provenance`：`{kind: "original_osm", source: "原始地图来源"}`。
  * `patches`（可选）：提供 `nodes`、`edges`、`connections` 补丁文件重新用 `netconvert` 编译；**存在修补时必须提供 `patch_evidence`**，且输出到新目录、保留旧候选。
* **拓扑、停车线与车道核验**：
  * `required_movements`：必选转向运动清单（`from`、`to`、`fromLane`、`toLane`）。
  * `stop_lines`：逐车道停车线定义 `{edge, from_lane, pos_m, tls_id, link_index, to_edge?}`（`from_lane` 必填）。
  * `lane_mapping`：观测车道号到 SUMO 车道的映射 `[{edge, observed_lane_id, sumo_lane_index, evidence}]`。
  * `geometry_review`：绑定网络与停车线 SHA-256 哈希、核验者及本地证据文件的审阅记录。

### 3. 轨迹地图匹配与诊断（`map-match-tracks` / `diagnose-trajectories`）

* **地图匹配参数（`sumolib.route.mapTrace`）**：
  * `radius_m`（默认 `30` m）、`fill_gaps_m`（默认 `200` m）、`sample_stride`（默认 `10`）、`backward_tolerance_m`（默认 `5` m）、`max_alternative_path_m`（断连替代路径搜索上限，默认 `500` m）、`vehicle_class`（默认 `passenger`）。
  * `infer_lane_mapping`（布尔）：按观测 `observed_lane_id` 自动生成一一车道映射候选（仍需历史复核）。
* **匹配歧义诊断参数**：
  * `ambiguity_check`（默认 `true`）、`ambiguity_max_endpoints`、`ambiguity_max_candidates`、`ambiguity_relative_gap`、`ambiguity_heading_weight`。
* **停车线证据分层开关（仅 `diagnostic_mode=true`）**：
  * `stop_line_decision`：结合队列头下界 `stop_line_interval_m = [queue_head_p95 + gap, lane_end]` 与几何先验做证据分层诊断，不自动改写路网。

---

## 三、阶段 3：需求、初始状态与信号配时重建的操作空间

### 1. 边界需求与初始状态（`reconstruct-demand` / `reconstruct-initial-state` / `build-demand`）

* **空间范围与入口/出口断面**：
  * `scope_edges`、`scope_junctions`：重建研究范围及域内全部连接节点。
  * `entry_edges`、`entry_positions_m`（`{edge: 断面位置米}`）以及精确向量断面 `entry_geometry={edge: {x, y, dx, dy, half_width_m}}`。
  * `expected_exit_edges`：最后一条范围内出口道路（允许保留 1 条观测支持的下游 `clearance edge`，仅用于完整通过出口连接，不计入研究范围评价）。
* **观测处理与重放控制**：
  * `max_gap_s`：跨入口断面线性插值允许的最大采样缺口，默认 `0.2` 秒。
  * `matched_tracks_override`：显式传入已核验的精修匹配轨迹重放需求与路线（不得用于隐藏漏车）。
  * `first_observation_policy=censored_candidate`（仅 `diagnostic_mode=true` 可用）：对窗口内首帧已出现的左删失车辆按首帧状态实例化，不外推上游帧，且标记真实入口时刻不可识别。
* **发车参数与插入诊断项**：
  * `min_gap_m`：`build-demand` 写入 `vType` 的最小车头间距，默认 `2.5` m（J2 诊断案例中设为 `0.5` m）。
  * `insertion_checks_by_vehicle`：逐车插入检查覆盖（仅允许设为 `collision`，必须附带 `recording_id`、`vehicle_id`、原因与证据，**禁止设为 `none`**）。

### 2. 信号配时推断与生成（`infer-signals` / `build-signals`）

* **有限静态候选搜索空间（`infer-signals` 的 `parameters.search`，总预算上限 `1000` 个候选）**：
  * `junction_id`：目标受控路口 ID。
  * `cycles_s`：候选信号周期列表（秒）。
  * `offsets_s`：候选相位差列表（按 `(t - offset_s) % cycle` 约定，与 SUMO 一致）。
  * `yellow_s`、`all_red_s`：黄灯与全红清空时长假设。
  * `stop_line_offset_m`：停车线距车道末端偏移假设。
  * `green_weight_sets`：扣除各组黄灯/全红后，剩余周期按正权重分配绿灯（每组至少 `5` 秒）。
  * `phase_orders`：放行组顺序排列列表（如 4 组时 `[[0,1,2,3], [0,2,1,3]]`）。
  * `grouping_strategy`：基于冲突矩阵生成放行组的策略，可选 `index_order`（默认）或 `observed_movements_first`（按观测支持优先分组）。
* **信号证据提取与推断增强开关**：
  * 基础判停阈值：`stop_threshold_m_s`（默认 `0.5 m/s`）。
  * Phase 1 逐转向证据（`movement_evidence`）：`allow_right_turn_on_red`（显式声明右转红灯放行）、`boundary_tolerance_s`（相位边界不确定容差，默认 `2` 秒）。
  * Phase 2 概率与周期推断（`signal_timing_inference`）：两状态 HMM 软停车、主周期与共识周期识别、Monte Carlo 时序不确定性、降采样敏感性、变点分析（`min_cycles_for_model_comparison` 默认 `6` 周期）。
* **方案选择与写入（`build-signals`）**：
  * 显式传入外部 `signal_plan`（`[{id, program_id, offset_s, phases: [{duration_s, state}]}]`），或同时提供 `signal_candidate_rank`（0 起始）+ `signal_selection_reason`（不默认选排名 0）。
  * `scope_to_routes=true`（仅诊断场景）：验证方案覆盖所有实际路径经过的 TLS。
  * **硬约束**：`release_rule_validation` 检测到冲突流同时为 `G` 时直接 `blocked`；严禁读取历史真值或路网自带 `tlLogic` 当答案。

---

## 四、阶段 4：仿真运行、联合核验与修复闭环的操作空间

* **仿真运行与核验参数（`export-case` / `run-simulation` / `validate-run` / `evaluate-against-observations`）**：
  * `duration_s`、`seed`（默认 `42`）、`timeout_s`、`step_length_s`（默认 `0.1` 秒）。
  * 配对与插入容差：`time_tolerance_s`（默认 `0.051` 秒）、`insertion_delay_tolerance_s`（默认 `0.2` 秒，仅显式冻结后判 `fail`）。
  * 评价范围与重建范围分离：`evaluation_scope_edges`、`evaluation_scope_junctions`。
  * 入口深度诊断：`diagnose_entrance=true`（0.5 秒步长采样同车道 80m 占用、保险杠净距、候选信号与实测占用，排查竞争原因）。
* **证据驱动的单因素修复试验（`repair_plan.json` → `repair_experiment`）**：
  * `scene-verify` 输出 `reconstruction_feedback.json` 与 `repair_plan.json`。
  * Agent 可通过 `scene-traffic` 提交 `repair_experiment: {action_id, experiment_id, approved}`（如 `R-INSERTION`），在独立新目录仅修改合同声明的单因素参数，随后串行执行 `scene-run → scene-verify` 生成 `revision_comparison`，按固定验收条件决定接受或回退。

---

## 五、阶段 5：行为标定的操作空间（`calibration-*`）

进入标定阶段后，**路网、需求、初始状态、信号配时与车辆实测尺寸全部锁定**，操作空间收束为以下三部分：

### 1. 连续行为参数空间（`calibration-parameters`）

* **TraCI 审计覆盖的 20 项 `vType` 运行字段**：
  `accel`、`decel`、`emergencyDecel`、`apparentDecel`、`tau`、`sigma`、`maxSpeed`、`speedFactor`、`speedDev`、`actionStepLength`、`minGap`、`length`、`width`、`height`、`mass`、`minGapLat`、`maxSpeedLat`、`latAlignment`、`impatience`、`vClass`。
* **允许开放标定的子集**：仅限在 `parameter_space` 中明确声明为 `kind: "continuous"`、带 `[min, max]` 物理上下界且状态为 `approved`（或诊断模式 `diagnostic`）的连续行为参数。
* **当前 J2 条件 BO 案例（`scenarios/junction2-bo-experiment.json`）开放的 4 个 Krauss 跟驰参数**：

| 参数名 | 物理含义 | 基线值 | 允许搜索边界 |
| --- | --- | ---: | :---: |
| `accel` | 最大加速度（m/s²） | `2.6` | `[1.0, 4.0]` |
| `decel` | 期望减速度（m/s²） | `4.5` | `[2.5, 6.0]` |
| `tau` | 期望车头时距（s） | `1.0` | `[1.0, 2.0]` |
| `sigma` | 驾驶人随机不完美度 | `0.5` | `[0.0, 1.0]` |

* **程序强制禁止修改的参数**：车辆身份 `id`、实测几何尺寸（`length`、`width`、`height`、`mass`）、车辆类别 `vClass`、跟驰/换道模型族切换，以及不支持的联合约束与分布。*(注：换道模型名称需先经审计核验后，才可纳入批准的可调连续参数空间。)*

### 2. 评价指标与目标函数配置（`calibration-evaluation`）

正式 `calibration-prepare` 前须完成指标预筛选审批链：`probe-metrics → screen → 台账 decide/review → freeze-metrics`。

* **指标库范围**：`metrics/registry.json` 共实现 **24 项契约指标**（MAE、RMSE、一维经验 W1、二分类 Precision/Recall/F1），其中 **15 项支持轨迹/FCD 原生提取**，9 项需外部 `measurements`。
* **可配置项**：
  * `selected_metrics`：指定各指标 `id`、`role`（`objective` 进总分 / `diagnostic` 仅诊断）与 `settings`。
  * `weights`（非负且和为 `1`）与正归一化尺度 `normalization_scales`（仅在 `protocol_frozen=true` 时启用总分）。
  * 采样与范围配置：`sampling_and_interpolation`（`step_s`、`time_tolerance_s`、`max_observation_gap_s`、`min_samples`）、`spatial_scope.edges`、`simulation_cohort_policy`（如 `observation_vehicle_keys`）、旅行断面 `entry_exit_geometry`、流量断面 `section_geometry`。

### 3. 搜索算法、预算与独立开发验证（`calibration-search` / `calibration-validation`）

当前仅保留 **顺序单目标连续 GP-BO**（`SingleTaskGP + Standardize + qLogNEI`，Sobol 仅作内部初始设计或重复点补采），另提供可选单因素端点 `sensitivity` 分析。

* **搜索计划参数（`experiment_plan`）**：
  * 随机种子组：`seeds`（至少 2 个唯一非负整数，J2 案例为 `[42, 43, 44]`）。
  * 预算与规模：`max_candidates`（`2`–`1000`，J2 为 `41`）、`budget.max_runs`（如 `123`）、`budget.max_wall_time_s`（如 `900` 秒）、`step_length_s`（默认 `0.1` 秒）。
  * BO 超参（`plan.bo`）：`seed`、`initial_candidates`（含基线，如 `8`）、`noise_floor`（如 `1e-6`）、`num_restarts`（`4`）、`raw_samples`（`64`）、`mc_samples`（`64`）、`maxiter`（`60`）。
* **独立开发验证策略（`validation_policy`）**：
  * 种子与预算：`validation_seeds`（如 `[101, 102, 103]`）、`validation_budget`（如 `max_runs=6, max_wall_time_s=120`）。
  * 验收门槛：`min_relative_improvement`（如 `0.05`）、`coverage_tolerance`（如 `0.01`）、`require_coverage_non_degradation`（逐种子覆盖率不得退化）。

---

## 六、全程不可逾越的“操作红线”（程序守卫强制阻止）

1. **禁止数据与答案泄漏**：搜索期间严禁读取最终留出（holdout）响应；严禁导入他人已完成/已标定的 SUMO 路网或将信号真值作为推断输入。
2. **禁止用行为参数掩盖场景错误**：路网、车道连接、停车线、信号或初始状态未验收通过前，正式标定入口直接阻断，不得在标定阶段混改路网或信号。
3. **禁止为了提分修改评价器**：`protocol_frozen=true` 后，指标、权重、尺度、时间容差与样本集合全部哈希锁定；缺失或无效运行直接拒收，绝不填零或重归一化权重。
4. **禁止覆盖基线与伪造通过**：每次试验必须写入新目录并自动登记 SQLite 台账与文件 SHA-256；`diagnostic_mode=true` 或单次工具 `success` 仅表示计算跑通，绝不自动等于验收 `pass`。
