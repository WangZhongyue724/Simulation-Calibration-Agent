# J2 单路口 jL0

- [视频](comparison.mp4) 依次展示实测、默认行为参数、jL0。视频采用种子 42。
- [标定参数](selected_candidate.json) 与 [逐种子评价](evaluation/before_after_by_seed.csv)。评价窗口为 08:30–08:37，采用种子 42、43、44，独立留出验证尚未执行。
- `inputs/` 存放共用网络和需求。按种子选择 `runs/seed*/comparison.sumocfg`。配置中的仿真结束时刻是运行参数，评分窗口由评价协议确定。
- 评价 JSON 保留原始证据路径。公开发布包含核心逐车、逐周期、排队和放行明细，完整原始轨迹输出保存在本地研究目录。
