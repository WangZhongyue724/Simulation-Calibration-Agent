# Lankershim 四路口主干线

**结果入口** · [当前 R14 基线、双屏视频和近期试验](review/index.html)

2026-11-29 几何审核版。覆盖 J1（US 101 匝道）、J2（Campo de Cahuenga Way / Universal Hollywood Drive）、J3（MTA Driveway / Main Street）、J4（Valley Heart Drive / James Stewart Avenue）。J1 是三岔口。

- [路网审核报告](review/corridor_review.md)
- [轨迹映射与修复报告](review/trajectory_mapping_report.md)
- [几何与连接标准核验](review/geometry_connectivity_check.md)
- [四路口历史停车线与首车复核](review/stopline_validation/README.md)
- [四路口信号相位与配时推断](review/signal_inference/README.md)
- [四路口配时修复与复核](review/signal_refinement/README.md)
- [四路口交通输入与实测、仿真对比视频](review/traffic_replay_20261130/README.md)
- [四路口逐口修复、三种子复核与新版全线视频](review/corridor_repair_20261130/README.md)
- [四路口历史影像叠图](review/corridor_historical_aerial_overlay.png) · [同一范围纯底图](review/corridor_historical_orthophoto.png) · [影像配准记录](review/corridor_historical_aerial_manifest.json)
- [主干线总图](review/corridor_overview.png) · [四路口局部叠图](review/corridor_junctions_4panel.png) · [横向误差图](review/corridor_centerline_audit.png)
- [SUMO-GUI 打开配置](network/corridor.sumocfg) · [SUMO 路网文件](network/corridor.net.xml) · [结构化评价结果](review/corridor_audit.json)

| 目录 | 内容 |
|---|---|
| `network/` | 当前审核路网、SUMO-GUI 配置、节点与车道连接 XML、参考定义、构网日志 |
| `reconstruction/` | 构网和指标核验脚本 |
| `review/` | 审核报告、对比图、指标 JSON |
| `sources/` | 转入 SUMO 坐标的历史 GIS 线条、历史报告页 |
| `verification/` | 隔离试车、带预览配时的试车、自动测试和本次构网迭代 |

从仓库根目录复现。需可用的 SUMO Windows 安装以及 Python 的 NumPy、Pandas、Matplotlib。新版本使用不同目录名，保留当前审核版。

```powershell
python -m corridor.reconstruction.build_corridor --output corridor/rerun_20261129/network
python -m corridor.reconstruction.stopline_review --net corridor/rerun_20261129/network/corridor.net.xml --output corridor/rerun_20261129/review
python -m corridor.reconstruction.audit_corridor --folder corridor/rerun_20261129/network --gis corridor/sources/gis.json
python -m unittest corridor.verification.test_corridor -v
```

原始轨迹、坐标转换和 J2 基线由脚本从原位置只读引用。后续四路口的需求、信号、标定和评价产物应继续放在 `corridor/` 下。

历史影像叠图使用美国交通部 NGSIM 原始正射 TIFF 及自带坐标文件。图中白色区域为原影像覆盖范围之外。用 `python -m corridor.reconstruction.plot_aerial_overlay` 可从 `sources/ngsim_ortho.zip` 重绘。
