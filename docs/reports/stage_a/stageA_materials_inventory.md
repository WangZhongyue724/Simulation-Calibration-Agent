# 阶段 A 资料清单（J2 精简版）

更新：2026-10-31。练习窗口为 **2005-06-16 洛杉矶当地时间 08:30—08:35，含起点、不含终点**；选定 J2。

保留轨迹、地图和直接用于 J2 的配套资料；本次恢复历史 CAD/GIS，并取得历史正射影像的 J2 裁切：

| 材料 | 实际文件与位置 | 状态 | 来源与用途／疑问 |
| --- | --- | --- | --- |
| 车辆轨迹 | [trajectories.csv](../../../data/raw/trajectories.csv) | 已取得 | 原有文件，准确下载 URL 和导出条件待补记；保留完整原文件，没有改写。 |
| 当前地图 | [map.osm](../../../data/raw/map.osm) | 已取得 | 文件头标注 OpenStreetMap，导出 URL／日期待补记；仅作位置参考，不代替历史道路图或信号配时。 |
| 字段说明 | [Lankershim_Blvd_Metadata_Documentation.pdf](../../../data/external/references/Lankershim_Blvd_Metadata_Documentation.pdf) | 已取得 | [官方字段说明附件](https://data.transportation.gov/api/views/8ect-6jqj/files/38de7132-edbb-44ea-b9c5-c53b33317ee5?download=true)，解释编号与单位；坐标分区存在 Zone 5／Zone III 内部表述不一致，配准前需核实。 |
| 早期官方分析报告 | [data-analysis-report-0830-0845.pdf](../../../data/external/references/data-analysis-report-0830-0845.pdf) | 已取得 | 下述官方旧版包的 data-analysis 子包；Figure 2 用于核对 J1—J4 与实际路名。 |
| 历史道路示意图 | [study_area_historical_road_sketch.png](../../figures/study_area_historical_road_sketch.png) | 已取得（从报告渲染） | 上述报告 PDF 第 8 页、印刷页码 3、Figure 2；不按比例绘制，不能直接精确量停车线。 |
| J2 历史路口图 | [int088.JPG](../../../data/external/signal_archive/int088.JPG) | 已取得 | 官方旧版包 signal-timing 子包的 intersection-images/int088.JPG；核对车道和转向。088 是控制器编号。 |
| J2 配时表 | [int088.pdf](../../../data/external/signal_archive/int088.pdf) | 已取得 | signal-timing 子包的 signal-timing-sheets/int088.pdf；留供后续解释信号相位。 |
| J2 实时信号记录 | [RSM088-061605.txt](../../../data/external/signal_archive/RSM088-061605.txt) | 已取得 | signal-timing 子包的 real-time-split-monitor-reports/Original Text files/RSM088-061605.txt；使用前需与轨迹对时。 |
| 历史 CAD 及图例 | [LA-UniversalCity.DWG](../../../data/external/historical_geometry/LA-UniversalCity.DWG)、同目录 DXF 和 legend.jpg | 已重新取得 | 官方旧版包 CAD；DXF 为本机 AutoCAD 导出。包含标线与部分行车道边缘，不等于完整竣工路缘图。 |
| 历史 GIS | [LA-UniversalCity.shp](../../../data/external/historical_geometry/LA-UniversalCity.shp)、同目录 .shx/.dbf | 已重新取得 | 官方旧版包 GIS；3483 条线要素，用于几何及标线配准。原始 .prj 未取得。 |
| 历史正射影像 | [J2_original_ortho_crop.png](../../../data/external/historical_geometry/J2_original_ortho_crop.png)、同名 .pgw；[SUMO底图](../../../data/external/historical_geometry/J2_orthorectified.png) | 已取得，保留 J2 裁切 | 官方旧版包 aerial；原 TIFF 所在子包已通过 CRC。拍摄日期未注明，不能证明与录像同一天。全幅大文件不保留。 |
| 几何资料校验 | [sources_and_validation.json](../../../data/external/historical_geometry/sources_and_validation.json) | 已建立 | 保存官方来源、子包 CRC 结论、保留文件 SHA-256；坐标与影像限制详见阶段 B 第 8 项报告。 |

上述配套资料于 2026-10-29 从 [美国交通部官方旧版配套包](https://data.transportation.gov/api/views/8ect-6jqj/files/0bfd5672-08e8-4a89-929f-10ecf25bad22?download=true)取得，压缩成员已通过 CRC 校验。本次精简复制后逐项检查副本与原取得文件的 SHA-256 一致。

## 已删除与仍缺少的材料

此前按 J2 练习范围删除过其他路口图与配时、检测器、GIS／CAD、第二时段报告、截断视频及派生片段、重复压缩包和临时代码。**GIS／CAD 已于 2026-10-31 恢复并用于构网**；检测器、完整视频等未在本次恢复。直接支撑当前成果的构网源代码保留，其余下载与转换缓存清理。

**完整视频、原始投影定义 .prj、法定停车线工程确认、完整路缘竣工图未取得；完整边界到达和可用的真实信号时间轴仍未解决。** 历史正射航片现已取得并保留 J2 裁切，不再列为缺失。GIS 横向标线和历史影像支持口门位置识别，但不能夸大为精确停车线工程确认；现代 OSM 不代替历史几何或配时。

## 结果

- **当前推荐路网**：[历史路网建立报告](../stage_b/stageB_08_J2_historical_network_build_report.md)、[打开方式](../../../src/reconstruction/network/README.md)、[SUMO配置](../../../configs/network/j2.sumocfg)、[历史影像叠加图](../../figures/14_J2_historical_imagery_and_sumo_lane_overlay.png)。14 条普通边、46 条分段普通车道、20 条 J2 受控连接，包含四臂和北侧车库口。真实信号及需求未配置。以下旧图与旧断面统计保留原口径，新旧坐标不可直接混用。

- [J2 选择说明](stageA_J2_selection_notes.md)：四项核查结果和选择理由。
- [五分钟全部位置点，按 int_id 着色](../../figures/01_five_minute_all_position_points_int_id.png)。
- [J2 方向与车道代码](../../figures/02_J2_directions_and_lane_codes.png)。
- [J2 直行与转向示例](../../figures/03_J2_through_and_turn_examples.png)。
- [南进口断面与过线统计说明](stageA_section_and_crossing_statistics_notes.md)：入口线 y=60 米、候选通过断面 y=107 米；真实停车线尚未确认。
- [断面位置图](../../figures/04_J2_south_approach_section_positions.png)、[逐车过线复核图](../../figures/06_J2_south_approach_per_vehicle_crossing_review.png)。
- [过线事件表](../../../outputs/statistics/J2_south_approach_crossing_events.csv)、[30 秒计数表](../../../outputs/statistics/J2_south_approach_30s_counts.csv)、[到达／通过曲线](../../figures/05_J2_south_approach_arrival_and_passage_curves.png)。
- 阶段 B 第 1 步：[范围与边界说明](../stage_b/stageB_01_J2_extent_and_boundary.md)、[候选范围草图](../../figures/07_stageB_J2_extent_and_boundary_sketch.png)。南侧候选模型边界为 y=35 米，原 y=60 米保留为内部观测断面；东西到达覆盖和边界排队风险仍待核实。
- 阶段 B 东西支路：[完整性核查说明](../stage_b/stageB_02_J2_east_west_branch_data_completeness_check.md)、[39 辆逐车核查表](../../../outputs/statistics/J2_east_west_branch_per_vehicle_completeness_check.csv)、[轨迹覆盖图](../../figures/08_J2_east_west_branch_trajectory_coverage_check.png)。已记录车辆可辨认来向／转向，但窗内新轨迹中西侧 3 辆、东侧 12 辆缺少 V0 入口跨界记录，另有东侧 2 辆初始在场；不能据此宣称边界到达完整。
- 阶段 B 路网映射：[说明](../stage_b/stageB_05_J2_sumo_network_mapping.md)、[打开方式](../../../archive/legacy/j2_sumo/README.md)、[SUMO 配置](../../../archive/legacy/j2_sumo/j2.sumocfg)、[映射图](../../figures/11_J2_sumo_network_mapping_draft.png)。已建立可加载的主路口拓扑草案及编号对照；真实几何、侧向输入、车库口、信号时间和初始车辆未验收。
- 阶段 B 车道核查 V1：[核查报告](../stage_b/stageB_06_J2_lane_and_connection_check.md)、[当前路网图](../../figures/12_J2_lane_check_revision_v1.png)、[逐车观测样本](../../../outputs/statistics/J2_lane_connection_observed_samples.csv)、[样本汇总](../../../outputs/statistics/J2_lane_connection_sample_summary.csv)。修正东西出口各三车道及目标车道映射；当前42条分段普通车道、20条J2连接。展开位置、停车线、渠化仍待核实，图11为旧版。
- 阶段 B 历史信号：[导入与核验报告](../stage_b/stageB_07_J2_historical_signal_import_and_validation.md)、[候选配置](../../../archive/legacy/j2_sumo/j2.historical_candidate.sumocfg)、[灯色与轨迹核对图](../../figures/13_J2_historical_signal_candidates_and_trajectory_check.png)。历史黄灯、全红、相位及 RSM 已转为候选，但参考点假设未通过轨迹核验（257个事件中57个候选红灯）；未替换原全红配置，不作正式标定输入。
