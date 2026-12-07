# 官方 SUMO 信号路口示例

本目录复制自本机 SUMO 1.28.0 的 `docs/tutorial/traci_tls`。在官方 `runner.py` 的启动入口增加了按脚本位置设置工作目录的处理，仿真和信号控制逻辑沿用官方示例。场景为教学用四进口信号路口，不是实际 J2。

官方说明：https://sumo.dlr.de/docs/Tutorials/TraCI4Traffic_Lights.html

## 自己用 Python 启动

在 PowerShell 中运行：

```powershell
cd C:\Users\wzy\Desktop\input\input\src\legacy\sumo_example
python runner.py
```

打开 SUMO-GUI 后，点击工具栏绿色三角形 **Run** 开始仿真。仿真由 Python 的 TraCI 循环推进并控制信号；完成后 Python 会结束，图形窗口可能自动关闭。需要观察车辆时，可使用 GUI 的暂停按钮或调整运行延迟。

无图形窗口、直接运行至结束：

```powershell
python runner.py --nogui
```

运行时需要已有的环境变量 `SUMO_HOME=C:\Program Files (x86)\SUMO\`。本机已确认 Python 能导入该目录下 `tools/traci`，无需另装 TraCI 包。脚本会自动以自身所在目录定位 data 和输出文件，也支持从 input 目录运行：

```powershell
python .\sumo_example\runner.py
```

## 主要文件

- `runner.py`：官方 Python 启动、车辆生成、检测器查询与信号控制脚本。
- `data/cross.sumocfg`：仿真配置入口。
- `data/cross.net.xml`：官方路网，含信号设置。
- `data/cross.det.xml`：检测器配置。
- `data/cross.rou.xml`：每次由官方脚本重新生成的车辆与路径。
- `tripinfo.xml`：每次运行生成／覆盖的逐车行程输出。
- `baseline_tripinfo.xml`：本次首次无界面验证完成后的行程输出，单独保留以免被后续 GUI 运行覆盖。
- `run.log`：首次无界面验证的运行日志。

## 已验证的结果（2026-10-30）

首次运行时已核对 runner.py 与安装目录官方脚本相同。随后修复了从其他目录启动时找不到 data 的问题，并从 input 目录重新验证 `python .\sumo_example\runner.py --nogui`：正常结束，仿真结束时间 3728 秒；计划车辆 768 辆，插入 768 辆，完成行程 768 辆，车辆 ID 无重复，所有 arrival 均有效。结束时运行中车辆为 0、等待插入车辆为 0。

本次只完成“用 Python 启动并运行官方示例”。没有修改配置、进行参数标定或建立真实 J2 场景。
