# 仿真执行与对比渲染

`make_comparison.py` 负责：从轨迹重建观测子集、生成诊断网络、运行 SUMO、渲染
左侧实测／右侧仿真的对比视频。场景数据和每次运行的输入输出位于
`outputs/archive/south_only/sim/`；需求注入实现位于
`src/reconstruction/demand/initialize_observed.py`。

本目录不修改路网、需求、信号或评价口径。
