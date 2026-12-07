# Lankershim 交通仿真标定

本仓库的当前发布版包括 J2 单路口及 J1–J4 四路口干线。

| 场景 | 当前版本 | 视频 | 指标 |
| --- | --- | --- | --- |
| J2 单路口 | `jL0`，开发期跟驰和换道标定候选 | [实测、默认参数、标定后](releases/j2/comparison.mp4) | [逐种子结果](releases/j2/evaluation/before_after_by_seed.csv) |
| J1–J4 干线 | `R14`，当前选定的干线标定版 | [实测与标定后](releases/corridor/comparison.mp4) | [分路口、分转向结果](releases/corridor/evaluation/movements.csv) |

[单路口发布说明](releases/j2/README.md) · [四路口发布说明](releases/corridor/README.md) · [阶段核验证据](docs/README.md)

## 运行

安装 SUMO 和 Git LFS。克隆后用 `git lfs pull` 获取两支视频和原始轨迹。以下命令从仓库根目录启动已整理的种子 42 配置。

```powershell
sumo -c releases/j2/runs/seed42/comparison.sumocfg --seed 42
sumo -c releases/corridor/runs/seed42/period1/traffic.sumocfg
sumo -c releases/corridor/runs/seed42/period2/traffic.sumocfg
```

`src/`、`configs/`、`corridor/` 和 `tests/` 保留当前代码与配置。发布目录内的历史评价 JSON 保留原始证据路径，部分旧试验依赖和原始运行输出仅存于本地研究档案。J2 的 `jL0` 尚待独立留出验证。两支视频均使用种子 42。
