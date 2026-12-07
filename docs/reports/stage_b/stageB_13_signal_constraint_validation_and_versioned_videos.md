# 信号约束核验与分版视频

日期：2026-10-31。按本轮要求：可靠信号资料固定，未知量单列为受约束待估项；修改前后视频分别保留。

**已完成受约束重建版视频和模型运行核查；尚未通过真实灯色的独立核验。** 新视频不是“已恢复准确实际灯色”的正式真值版本。原始轨迹、原始RSM、历史主路网及修改前视频均保留。

## 1. 直接打开成果

- [修改前：90秒假设信号视频](../../../outputs/videos/01_before_90s_assumed_signal.mp4)。
- [修改后：RSM约束重建候选视频，未完全核验](../../../outputs/videos/02_after_rsm_candidate_unverified.mp4)。
- [新视频第0秒](../../../outputs/archive/south_only/sim/signal_versions/after_signal_change/initial_state_comparison.png)、[约08:30:45预览](../../../outputs/archive/south_only/sim/signal_versions/after_signal_change/preview.png)。
- [录像与轨迹位置叠加核查](../../../outputs/experiments/signal_evidence/eval/video/camera2_identity_montage.jpg)。

两份均为左侧实测轨迹重绘、右侧SUMO自主运行。新视频画面持续标注“RSM约束重建”“时钟−28秒候选”“未完全核验”，灯色指示来自SUMO实际控制状态，不是人工读出的真实灯色。

## 2. 原录像核验取得了什么

从[交通部官方录像包](https://data.transportation.gov/Automobiles/Next-Generation-Simulation-NGSIM-Program-Lankershi/uv3e-y54k)读取Camera2原始文件的256MiB压缩前缀，解码到约670.8秒，覆盖本次08:30—08:35观察窗口。它仍是前缀，不是完整AVI，不能称完整文件CRC已校验；末端有截断解码警告，不影响已检查的窗口内帧。来源和哈希见[扩展下载记录](../../../outputs/experiments/signal_evidence/eval/video/camera2_extended_provenance.json)。

用历史正射图与录像固定地物配准：121个SIFT候选匹配，RANSAC保留44个内点，中位残差约0.67像素。配准只确定空间关系，不用于挑选信号参数。[固定地物匹配图](../../../outputs/experiments/signal_evidence/eval/video/camera2_static_matches.jpg)、[坐标网格](../../../outputs/experiments/signal_evidence/eval/video/camera2_registered_grid.png)。

随后不使用RSM，利用移动车辆车身位置与录像帧间变化匹配时钟。整数秒搜索中，**AVI第120秒对应轨迹08:30:00**的解释最强；65个样本时刻，车身采样点命中率约0.902。相邻±2秒解释分别约0.525和0.501。这些是匹配分数，不是计时准确率或置信概率。

检查了录像120、160、180、220、260、280、320、360、400、420秒的逐车编号叠加，支持上述秒级对应。例如：08:30:00的S1-174、213、214，08:30:40至08:31:40仍在南侧候选线附近的S1-255，以及北侧等待的S1-261。完整原帧和叠加在`outputs/experiments/signal_evidence/eval/video/identity_checks/`。

0.1秒搜索出现相邻多个高分解，受帧差取样跨度、车身投影和轨迹定位影响，**没有唯一确认到0.1秒**；AVI头部约10.00001fps也不能直接解释成可靠真实时钟漂移。当前仅采用名义10fps的帧编号与秒级对应，不能写成精密校时已通过。

检查了多个灯头候选区域及其跨时段裁切，还扫描了固定像素的红绿变化。强红绿变化主要对应道路上的红／绿车辆；本次没有得到可直接辨认、可追溯的真实灯色切换。见[灯头区域裁切](../../../outputs/experiments/signal_evidence/eval/video/camera2_lamp_temporal_montage.png)。**可直接确认的真实信号转换数仍为0。** 车辆起步没有被当成直接灯色证据。

## 3. 28秒与官方说明的差异

[Su的历史研究](https://escholarship.org/uc/item/9570v0wj)给出J2控制器相对录像／轨迹约快28秒，因此候选转换是“轨迹时间≈088时间−28秒”。官方说明第14页的第一段起点对应RSM08:27:34，若直接套用轨迹08:28:00，则是“轨迹时间≈RSM时间＋26秒”。二者相差54秒。

本次原录像对时说明：轨迹名义08:28开始与Camera2录像起点基本相符，不能靠把录像整体再挪54秒解决冲突。在“TIME为协调2／6绿灯结束、同一行记录”的同一假设下：

| 时钟解释 | 绿灯候选事件 | 黄灯候选事件 | 红灯矛盾候选 |
| --- | ---: | ---: | ---: |
| J2专用历史研究约−28秒 | 219 | 7 | 9 |
| 把官方说明直接解读为J2统一＋26秒 | 24 | 6 | 205 |

这支持优先使用J2专用−28秒作为待估先验，反对把＋26秒未经区分直接套到088。**但它没有证明官方说明为什么不同，也没有独立确认RSM的TIME字段语义。** 不宣称来源差异已经完全消除。

## 4. 可靠量和待估量分别怎样处理

| 内容 | 本轮处理 | 状态与边界 |
| --- | --- | --- |
| 原RSM、TIME、TP、CYC、OFS及逐相位整数列 | 原文件和抄录值不变；使用CYC=100、OFS原值25 | OFS不直接当成SUMO时钟偏移 |
| 历史相位控制对象、黄灯及全红 | 按历史表固定 | 黄红没有参与误差优化 |
| 088与轨迹时钟差 | 候选−28秒 | 历史近似先验；局部检验范围−35至−21秒是研究搜索范围，不是置信区间 |
| RSM TIME及行归属 | 候选为本行协调2／6绿灯结束 | 仍是离散解释待估项；未取得历史格式手册 |
| 整数绿灯的精度／取整方式 | 候选假设为四舍五入，每个非零绿灯在原整数±0.5秒内；0保持0 | 取整方式未证实，不能称原始真实小数值已恢复 |
| 右转许可 | 历史overlap父相位与本向绿灯给小绿；红灯右转暂不放行 | 保守候选；共享车道、真实红灯右转和行人限制未核实 |
| 行人 | 用p8时长约束周期结构，不创建行人主体 | 无行人交互，不能代表真实人车冲突 |

为使100秒周期、两环屏障和历史黄红自洽，仅在上述±0.5秒假设内做最小平方的数据闭合。p8同时约束东西阶段总时长。各非零绿灯的推导修正最大0.48秒，全部在假设范围内；零相位不添加空黄红。**没有优化延误、车辆误差或重新设计绿信比，原始记录未修改。** 如果历史手册表明不是该取整方式，这一候选必须重建。

逐项原值、推导值和差值：[green_reconciliation.csv](../../../outputs/archive/south_only/sim/signal_versions/after_signal_change/green_reconciliation.csv)。候选相位时间表：[inferred_phase_intervals.csv](../../../outputs/archive/south_only/sim/signal_versions/after_signal_change/inferred_phase_intervals.csv)。SUMO控制时间表：[inferred_tls_timeline.csv](../../../outputs/archive/south_only/sim/signal_versions/after_signal_change/inferred_tls_timeline.csv)。

## 5. 剩余9个矛盾怎样处理

全部车辆与事件保留，没有为了减少矛盾而删除。重新检查后，5辆在原候选线之后还有长时间低速等待：

| 车辆 | 原候选跨线时刻s | 之后速度低于0.5m/s的累计时长s | 诊断性“再向前6m且速度大于2m/s”的时刻s |
| --- | ---: | ---: | ---: |
| S1-255 | 39.42 | 106.9 | 149.2 |
| S1-261 | 51.78 | 89.6 | 144.5 |
| S1-337 | 85.48 | 17.0 | 105.6 |
| S1-454 | 154.68 | 46.9 | 204.5 |
| S1-485 | 239.01 | 20.7 | 262.0 |

它们说明原候选过线不能直接视为立即放行，涉及停车线候选位置、慢速前移和断面语义。**6米只是诊断距离，不是新认定的真实停车线，也没有用它替换原事件或重新宣布红灯数为0。**

另外4辆213、214、447、1425仍需结合真实灯色判断。其中447约11.22m/s跨线，不能归结为停车前移；可能涉及切换时刻、断面偏差、轨迹误差或真实晚通过，现有证据不能选择其一。详见[9事件追查表](../../../outputs/experiments/signal_evidence/eval/nine_anomaly_followup.csv)。

## 6. 新视频与运行检查

除信号程序及其明确列出的右转候选处理外，未更改车辆筛选、实际输入、初始状态、道路几何、连接、行为参数、步长、种子和显示范围。新网络去除tlLogic后与原诊断网络的XML结构、属性及连接一致；历史主路网没有修改。

- 101辆输入计划与修改前逐项一致；5辆初始车辆与实测一致，后续96辆保持相同采样输入。
- 每辆只在初始／入口设置一次状态，随后SUMO自由运行；位置和速度输入对账误差为0，方向误差为数值舍入量。
- 101辆均完成路线并通过观察出口；无碰撞、无teleport。
- 记录3787条SUMO实际灯色状态；与候选程序的差异仅发生在11个精确切换边界，符合0.1秒步长的端点表达，没有非边界程序偏离。
- 视频1600×1100、10fps、4倍速、936帧、93.6秒，展示08:30:00—08:36:14。已检查第0秒与预览，完整MP4解码无错误。

[运行核查JSON](../../../outputs/experiments/signal_evidence/eval/constrained_run_verification.json)、[视频与输入清单](../../../outputs/archive/south_only/sim/signal_versions/after_signal_change/manifest.json)。

**可用范围：**可比较90秒假设信号与RSM约束重建方案下的车辆表现，并继续排查边界、停车线和控制假设。不能用这个视频证明已恢复精确实际信号，也不能将全部误差归因于驾驶行为参数。东西向、红灯右转及行人交互仍不足以独立验证全路口。

复现脚本：[build_constrained_video.py](../../../src/reconstruction/signal/build_constrained_video.py)，在项目根目录运行`python signal_reconstruction/build_constrained_video.py all`。它仅写入独立的修改后目录，保留修改前视频。脚本依赖与原视频相同：SUMO、pandas、numpy、Pillow、imageio-ffmpeg；录像核验另使用本项目局部OpenCV依赖。
