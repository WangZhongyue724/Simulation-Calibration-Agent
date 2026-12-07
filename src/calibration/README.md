# 固定评价器与基础标定模型

已实现：一次仿真 → 统一指标提取 → 运行有效性检查 → 六组实测／仿真对比图 → 可双击HTML报告 → 迭代记录。没有启动BO、随机搜索或自动选择最优参数。

**查看结果：[打开仿真结果总览](../../outputs/index.html)。** 南进口单次运行写入 `outputs/experiments/model_validation/eval/runs/<运行编号>/evaluation/report.html`。

## 基础模型与参数

- 显式固定`carFollowModel=Krauss`、`laneChangeModel=LC2013`，与原场景的默认模型一致；这是可复现起点，不声称其一定最优。
- 当前共享开放参数：`tau`、`minGap`、`accel`。101辆使用同一行为参数向量，车型和实测尺寸不改，不逐车拟合。
- `speedFactor`接口已实现，但13.89m/s占位限速尚未核实，默认锁定为1。`decel=4.5`、`sigma=0.5`、`speedDev=0`保持固定。
- [base_model.json](../../configs/calibration/base_model.json)保存参数状态、单位及起步边界。tau 0.6—2s、minGap 1—4m、accel 0.8—3.5m/s²只是本项目试运行工程边界，不是文献“真实范围”或最优结果。
- [parameters.json](../../configs/calibration/parameters.json)是每次手动运行的输入。改这份文件即可；不要直接修改每辆车的XML来制造逐车拟合。
- 实测到达、路线、车辆尺寸、初始与入口状态、路网几何和连接固定。信号作为`baseline`／`rsm`两个明确场景选择，不与行为参数混在一起自由搜索。

## 怎么运行

在项目根目录`C:\Users\wzy\Desktop\input\input`打开PowerShell。以下`python`应是安装了依赖的Python；本次验证使用Python 3.12.14、SUMO 1.28.0。

```powershell
# 如果当前Python缺少依赖，安装一次
python -m pip install -r requirements.txt

# 只评价已有两次仿真，不重跑SUMO
python src/calibration/evaluation/evaluate.py --compare-existing

# 用parameters.json运行一次RSM候选场景，自动评价并画图
python src/calibration/run.py --scenario rsm --seed 42

# 选择90秒假设信号场景运行一次
python src/calibration/run.py --scenario baseline --seed 42

# 用相同评价器分析某个已有运行
python src/calibration/evaluation/evaluate.py --run-dir "outputs/experiments/model_validation/eval/runs/001_krauss_baseline"

# 核验提取与失败处理规则
python -m unittest discover -s tests -v
```

新运行自动生成以北京时间命名的独立目录，不覆盖已有运行、视频或原数据。`--run-name`可指定单个目录名，已存在则拒绝覆盖。SUMO需位于PATH；TraCI读取本机SUMO的`tools`。

当前电脑可通过保留在 `.local-deps/` 的离线包运行。以下命令使用与离线包匹配的 Python 3.12：

```powershell
$env:PYTHONPATH = ".local-deps/plot_deps;.local-deps/video_deps;.local-deps/cv_deps"
$env:MPLCONFIGDIR = (Resolve-Path .local-deps/mplcache).Path
& "C:\Users\wzy\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" src/calibration/run.py --scenario rsm --seed 42
```

Windows 图中文字优先使用微软雅黑。

以后优化工具可调用：

```python
import sys
sys.path.insert(0, "src/calibration")
from run import evaluate

result = evaluate({"tau": 1.0, "minGap": 2.5, "accel": 2.6}, seed=42)
print(result["metrics"], result["diagnostics"], result["logs"])
```

当前返回分项误差；总分`objective=None`，因为相对权重和归一化尺度没有审核。评价器已实现加权接口，但不会任意把秒与车辆数相加。正式优化前应审核并固定协议，再重新建立该协议版本下的基线；不要将不同协议的分数混在一起。

停止准则及阈值的文献分析见[阶段B_14](../../docs/reports/stage_b/stageB_14_iteration_log_and_stopping_criteria_literature_analysis.md)。当前2次记录是默认核验与一次tau接线扰动，正式自动标定尚未开始；阈值提案未启用。

## 统一的评价口径

定义见[protocol.json](../../configs/calibration/protocol.json)，每份报告保存协议及SHA-256：

1. 固定101辆南进口完整子集：96辆后续车辆、5辆初始车辆，后者单列剩余旅行时间。
2. 共同起点是实测输入采样的时刻／位置；不能虚构SUMO入场前的轨迹。出口沿用N:y=165、W:x=−27、E:x=25及对应横向范围。
3. 车辆位置为前端中心点。实测从原始`trajectories.csv`提取完整括点，SUMO从FCD提取；两边相邻点必须连续≤0.100001s，方向与横向范围正确，再线性插值出口时间。
4. 输入车辆仍选08:30—08:35，统一跟踪与计数窗口为08:30—08:37，即420秒。14个完整30秒箱，没事件的箱补0；窗口内未完成不能剔除后评分。
5. 逐车指标：区间／剩余旅行时间、停车时间、停车次数、时间平均速度。停车按v<0.5m/s持续至少1秒，阈值交点线性插值；这是当前诊断约定，不是完整控制延误或通用排队标准。
6. 主指标：后续96辆旅行时间MAE；3个转向×14箱的出口事件计数MAE。辅助：Bias、RMSE、W1、累计计数差、停车和速度误差；分转向、初始／后续样本数及覆盖率单列。
7. 速度图按10秒箱做时间采样加权，并附车辆·秒暴露量；无车速度记NA，不能填0，也不能把采样行数当车辆流量。
8. 缺车、缺采样、缺括点、错出口、输入改变、路线／车身改变、路网连接改变、碰撞、teleport或未完成，运行判无效，主指标为NA。局部完成样本仍保留并明确标为不完整，不参与整体评分。

信号仍未通过真实灯色独立核验，且模型仅含101辆子集，不能据当前误差宣称完整J2标定成功；不输出整体进口道排队或缺乏交互数据支持的TTC／PET。

## 每次运行自动生成什么

| 文件／目录 | 内容 |
| --- | --- |
| `parameters_used.json`、`manifest.json` | 模型、参数、种子、信号场景、输入与运行核查 |
| `simulation.fcd.xml`、`tripinfo.xml`、`run.log` | 实际SUMO输出 |
| `input_state_audit.csv` | 从实际TraCI读取输入与参数值，验证参数确实生效 |
| `evaluation/metrics.json` | 分项指标、有效性、诊断、协议及来源／代码哈希 |
| `evaluation/per_vehicle.csv` | 全部101辆实测与仿真指标、差值和失败标记 |
| `evaluation/metrics_by_group.csv` | 分转向与初始／后续分组误差和样本数 |
| `evaluation/event_spot_checks.csv` | 初始车辆及各转向样例的出口前后两点与插值比例 |
| `evaluation/counts_30s.csv`、`cumulative_counts.csv` | 出口事件计数与累计曲线数据 |
| `evaluation/speed_profiles.csv` | 10秒速度及车辆暴露量 |
| `evaluation/figures/` | 每组图同时输出PNG和SVG，详见下表 |
| `evaluation/report.html` | 可双击的完整图表报告 |
| `outputs/experiments/model_validation/eval/iteration_history.csv`、`iteration_metrics.png` | 每次新运行的指标、参数与用途 |
| [迭代结果](../../outputs/experiments/model_validation/eval/iteration_results.html) | 各次运行报告入口与分项误差变化图 |

六组图：①逐车旅行时间与分布；②5辆初始车剩余时间；③分转向30秒驶出量；④累计驶出过程；⑤停车时间／次数；⑥分转向速度及对应车辆暴露量。无有效轨迹的失败运行只输出失败报告，不能伪造曲线或填零。

## 本次验证记录

- 11项测试通过：插值、反向／横向筛查、缺帧、停车积分、分箱补零、逐车与分布误差区别、锁定／越界参数拒绝，以及实际FCD删掉一辆车后运行必须无效。
- 两个既有场景均通过当前子集的运行有效性检查；这不是信号真值核验。
- 新建`001_Krauss_基础核验`：显式Krauss＋LC2013默认参数，指标与既有RSM候选逐项一致。
- 新建`002_parameter_wiring_tau1p1`：仅为验证参数接线，101辆实际TraCI读取tau均为1.1；全部完成，无碰撞／teleport。没有据此选择最优参数，默认参数仍为tau=1.0。
- 修正原初始化脚本的speedFactor恢复：现保留所配置因子，输入瞬间临时放宽后恢复该值，不再一律写成1。原视频未重跑或覆盖。

既有两版的后续车辆旅行时间MAE分别约27.227s和6.300s，转向30秒计数MAE约3.095和1.000辆。二者改变了信号场景／右转假设，不能将差异描述为行为参数优化效果。
