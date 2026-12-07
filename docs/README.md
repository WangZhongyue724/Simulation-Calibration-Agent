# 评价与重建证据

- **J2 单路口。** [路网重建](evidence/j2/j2_network_reconstruction_4panel.png)、[信号配时核验](evidence/j2/j2_signal_timing_4panel.png)、[需求与运行门禁](evidence/j2/j2_demand_and_validity_4panel.png)。各图的数值 JSON 在同一目录。这些是标定前各阶段的核验记录，具体场景状态以 JSON 为准。
- **四路口干线。** [停车线历史影像](evidence/corridor/stopline_history_4panel.png)、[逐车道队首核验](evidence/corridor/per_lane_head_review.csv)、[信号时间表](evidence/corridor/inferred_phase_timeline.csv)。信号时间表是重建证据，实际 R14 运行以各时段 SUMO 配置引用的配时文件为准。
- **数据来源。** NGSIM Lankershim Boulevard 原始轨迹在 `data/raw/`。本发布版中的指标表和 SUMO 输入位于 `releases/`。发布清单记录对应的本地研究路径。
