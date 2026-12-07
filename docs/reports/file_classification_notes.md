# 当前文件分类

整理日期：2026-10-31。**找视频请进入`outputs/videos/`，或双击`archive/repo_logs/old_entrypoints/open_videos.html`。**

| 类别 | 位置 | 保留用途 |
| --- | --- | --- |
| 可直接播放的视频 | `../../outputs/videos/` | 01修改前、02修改后候选；没有更改视频内容 |
| 阶段报告 | `stage_a/`、`stage_b/`、`network_and_materials/` | 将原顶层阶段文档归类；B13为本轮信号与视频说明 |
| 原始轨迹与辅助地图 | `../../data/trajectories.csv`、`../../data/map.osm` | 保留原始输入；路径保持兼容现有脚本 |
| 官方资料与历史几何 | `../materials/` | 字段说明、历史RSM、控制器设置、历史影像与GIS/CAD |
| 现用历史路网 | `../../src/reconstruction/network/` | 构网代码、源文件、SUMO网络、几何依据 |
| 视频代码与仿真结果 | `../../src/reconstruction/scenario/`、`../../src/simulation/` | 场景输入与运行产物在 scenario；筛选、仿真和编码脚本在 simulation；MP4集中移到顶部视频目录 |
| 信号代码与核查结果 | `../../src/reconstruction/signal/` | 固定量／待估量、候选时间表、逐车矛盾追查及生成脚本 |
| 原录像核验证据 | `../../src/reconstruction/signal/evidence_search/` | 保留扩展原录像、配准与对时结果、关键原帧和灯头核查；当前仍需继续核验 |
| 阶段A图表与统计 | `../figures/`、`../../outputs/statistics/` | 轨迹、断面、到达通过统计及历史核查结果 |
| SUMO入门练习 | `../../src/legacy/sumo_example/` | 官方示例、Python启动及输出读取练习 |
| 早期路网与归档 | `../../src/legacy/j2_sumo/`、`../../src/legacy/backup_before_initial_fix.zip` | 追溯旧版本；特别是`../../src/legacy/j2_sumo/j2.con.xml`仍被现有构网脚本引用，不能整目录删除 |
| 本地图像／视频依赖 | `../../src/_vendor/video_deps/`、`../../src/_vendor/cv_deps/` | 编码和录像核验仍需使用，保留 |

本次删除47个文件，释放约22.88MiB：字节完全一致的重复修改前视频、被扩展录像完整包含的短前缀、34张可再生成的抽帧临时图、Python缓存、中间探查文件、无用途提示日志、空日志和整理临时脚本。

原始轨迹、官方信号、较长原录像、关键核查证据和复现代码没有按“旧文件”一概删除。逐文件原因及删除前哈希见[整理记录](../../archive/repo_logs/file_organization_log_20261031.json)。
