# 控制器088真实信号资料与恢复核查

当前状态：**已选择并核验真实资料，尚未恢复可确认的绝对灯色时间轴。** 不以降低延误或优化绿信比为目标。

2026-10-31补证：[阶段B_12时间参考补证](../../../docs/reports/stage_b/stageB_12_J2_signal_timing_reference_evidence.md)。已找到J2约28秒控制器时钟差的历史研究及官方录像来源；协调绿灯结束参考下仍有9个候选矛盾，尚不能作为实测信号部署。新候选表及审计由`audit_coordinated_reference.py`生成，全部标为推断。

后续[阶段B_13](../../../docs/reports/stage_b/stageB_13_signal_constraint_validation_and_versioned_videos.md)：原录像扩大到约670秒，取得秒级车辆对时证据，5个原矛盾涉及过候选线后长时间等待；真实灯色仍未直接读出。按用户“可靠量固定、未知量受约束待估”要求，另生成RSM约束重建候选视频，详见`build_constrained_video.py`、`verify_constrained_run.py`和`constrained_run_verification.json`，不作为实测真值。

详见[真实信号核查报告](../../../docs/reports/stage_b/stageB_11_J2_real_signal_material_selection_and_recovery_check.md)。

- `selected_rsm_records.csv`：9行未修改的官方逐周期记录，CYC=100、OFS=25。
- `historical_phase_facts.csv`：历史控制对象、黄灯和全红；绝对切换时间为UNKNOWN。
- `current_network_phase_mapping.csv`：实际新网络20个linkIndex对应的历史控制对象，右转未决项单独标注。
- `official_signal_archive_members.json`：重取官方子ZIP后的成员目录与CRC结论，无额外088高频灯色日志。
- `current_geometry_events.csv`、`reference_hypotheses.csv`、`cycle_closure_audit.csv`：当前候选断面的解释反证检查，不能作为真实灯色答案。
- `real_signal_selection.json`：来源哈希、已确认事实、缺失证据及禁止误替换状态。
- `int088_page1.png`—`int088_page4.png`：从已有历史PDF渲染，便于逐页核对。
- `audit_signal.py`、`select_real_sources.py`：本次确定性核查脚本；没有运行配时优化器。
- `fetch_signal_archive.py`：从官方包读取信号子包并校验，仅提取088文件作同源对照。

原始信号文件见 [data/external/signal_archive](../../../data/external/signal_archive)。核查数据和图存于 [signal_evidence/eval](../../../outputs/experiments/signal_evidence/eval)。
