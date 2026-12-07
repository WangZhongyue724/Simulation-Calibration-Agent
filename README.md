# Lankershim J2 交通仿真标定

**四路口干线** · [R14 基线、对比视频、指标与试验](corridor/review/index.html)

**找图表、视频和报告：打开[结果总览](outputs/index.html)。** 同一页面可以查看当前成果、按版本浏览或按日期回看。从项目根目录运行 `python src/utils/organize_results.py` 可刷新索引。

统一评价器和 Krauss 基础模型的运行说明见[标定文档](src/calibration/README.md)。

- [01 修改信号前的视频](outputs/videos/01_before_90s_assumed_signal.mp4)
- [02 修改信号后的RSM约束候选视频](outputs/videos/02_after_rsm_candidate_unverified.mp4)（真实灯色尚未完全核验）

NGSIM Lankershim J2 单路口的数据整理、历史路网重建及 SUMO 练习项目。

## 当前进度

- 最新实测与仿真对比见[第 21 版指标图](outputs/experiments/j2_west_garage/eval/traffic_comparison/index.html)及[对比视频](outputs/videos/21_j2_garage_continuous_queue.mp4)。第 20 版作为标定对照。
- 已整理真实轨迹、历史 GIS/CAD、历史影像及信号资料。
- 已完成南进口候选断面的过线事件和30秒统计。
- 已建立历史几何路网并完成初步参数核查。
- 已完成101辆南进口子集的初始／入口状态对齐，建立固定口径评价器及Krauss基础模型，每次运行自动输出指标与对比图。
- 已增加 [J2 四进口交通流场景](outputs/experiments/four_approaches/sim/README.md)，在同一次 SUMO 运行中输入南、北、西、东四个进口的 310 辆观测车辆。
- 已用四进口停车后起步记录复核 [08:30–08:35 候选配时](outputs/experiments/signal_timing/eval/README.md)，得到用于对照的 −30 秒时钟候选。
- 全路口边界与交互、可靠真实灯色及正式评价权重仍待核实，当前不是已完成真实路口标定的完整场景。

新增[南进口完整轨迹子集对比视频](outputs/archive/south_only/sim/README.md)：101辆车，已按实测采样对齐5辆初始车辆及96辆入口车辆的位置、速度、朝向、车型和尺寸。此子集仍使用假设信号，不代表整个J2交通流或已完成标定。

信号补证见[阶段B_12](docs/reports/stage_b/stageB_12_J2_signal_timing_reference_evidence.md)：已找到J2专用历史校时研究、官方原录像包及部分预览，新增RSM协调结束参考核查；真实逐秒灯色仍待独立验证，未替换现有视频信号。

新成果见[阶段B_13](docs/reports/stage_b/stageB_13_signal_constraint_validation_and_versioned_videos.md)：取得更长原录像并完成秒级车辆对时；按“可靠量固定、未知量受约束待估”生成独立的RSM重建候选视频。它不是已通过真实灯色核验的最终版，修改前视频仍保留。

## 目录

| 路径 | 内容 |
| --- | --- |
| `data/raw/` | 只读输入，包含 Git LFS 轨迹与定位底图 |
| `data/external/` | 原始历史影像、GIS、信号材料和参考资料 |
| `configs/` | 路网、信号约束与标定协议 |
| `src/reconstruction/network/` | 历史路网构网脚本 |
| `src/reconstruction/signal/` | 信号证据、候选推断及原录像核验 |
| `src/reconstruction/demand/` | 初始车辆与入口需求注入代码 |
| `outputs/archive/south_only/sim/` | 场景数据、两次信号版本及运行产物 |
| `src/simulation/` | 对比视频的 SUMO 运行与渲染 |
| `src/calibration/` | 单次运行、评价器和参数搜索 |
| `src/utils/` | 结果索引维护 |
| `experiments/` | 按主题归档的诊断、修复和对比脚本 |
| `tests/` | 评价器、模型与既有运行回归测试 |
| `archive/legacy/` | 早期路网草案与 SUMO 官方示例 |
| `data/raw/trajectories.csv` | 原始轨迹，通过 Git LFS 保存 |
| `data/raw/map.osm` | 辅助定位地图，不作为2005年车道或配时真值 |
| `docs/reports/` | 阶段A、阶段B及路网资料来源报告 |
| `docs/figures/` | 轨迹、断面、曲线及历史影像叠加图 |
| `docs/notes/` | 研究笔记 |
| `outputs/latest/` | 第 21 版结果与第 20 版对照 |
| `outputs/experiments/` | 按主题分放仿真、评价、视频 |
| `outputs/archive/` | 早期版本、可复现实验快照与临时运行归档 |
| `outputs/videos/` | 历次对比视频 |
| `outputs/by_date/` | 按日期和版本浏览的成果归档 |
| `outputs/statistics/` | 过线事件、汇总和路网核查表 |

安装依赖使用 `python -m pip install -r requirements.txt`。本机离线依赖存于忽略跟踪的 `.local-deps/`，使用方法见[标定文档](src/calibration/README.md)。具体迁移位置见[目录对照表](archive/repo_logs/layout_20261126.tsv)。

开始阅读：[资料清单](docs/reports/stage_a/stageA_materials_inventory.md)、[数据内容与来源](docs/reports/network_and_materials/J2_network_modeling_data_content_and_sources.md)、[历史路网报告](docs/reports/stage_b/stageB_08_J2_historical_network_build_report.md)、[八项参数核查](docs/reports/stage_b/stageB_09_J2_network_eight_parameter_check.md)。

## 打开路网

安装 SUMO 并将 bin 加入 PATH 后，在项目目录运行：

```powershell
sumo-gui -c .\src\reconstruction\network\j2.sumocfg
```

当前配置仅用于几何检查，没有车辆需求，信号全红占位。不要用当前输出评估真实交通误差。

构网脚本使用 Python 标准库及 SUMO netconvert：

```powershell
python .\src\reconstruction\network\build_network.py
```

新路网坐标与早期 local_x/y 米制坐标不同，旧观测断面须转换／重新落点，不能直接复制同名坐标值。

## 下载大文件

本项目使用 Git LFS 保存大于 GitHub 普通文件限制的原始轨迹。安装 Git LFS 后克隆；若只有指针文件，运行：

```powershell
git lfs install
git lfs pull
```

## 数据出处与文件状态

数据来源与已知限制见资料清单及 `data/external/historical_geometry/sources_and_validation.json`。原始数据和官方示例各自遵循其来源许可／使用条件，本仓库不为第三方资料重新授予许可。

官方示例的 `baseline_tripinfo.xml` 包含768辆完整行程；当前 `tripinfo.xml` 是未完整闭合的运行输出，保留原状，不能直接交给XML解析器计算完整运行指标。
