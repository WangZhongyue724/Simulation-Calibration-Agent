# J2 SUMO 路网映射草案 V1

**本目录为旧草案。当前推荐查看基于官方历史影像与GIS重建的 [j2_historical](../../reconstruction/network/README.md)，完整依据见 [历史路网建立报告](../../../docs/reports/stage_b/stageB_08_J2_historical_network_build_report.md)。旧信号候选仍未通过核验，未移入新路网。**

## 历史信号候选（尚未通过真实时间轴核验）

新增 `j2.historical_candidate.sumocfg`，可用 `sumo-gui -c "C:\Users\wzy\Desktop\input\input\src\legacy\j2_sumo\j2.historical_candidate.sumocfg"` 查看候选灯色变化。它使用相同 V1 几何，不包含真实需求。原 `j2.sumocfg` 仍为全红占位，未被覆盖。

候选参考点由同一批轨迹筛选，257 个候选过线仍有57个落在候选红灯期间；不能称为真实配时。详见 [历史信号导入与核验](../../../docs/reports/stage_b/stageB_07_J2_historical_signal_import_and_validation.md)。`rebuild.ps1` 仅重建原正式草案，不会自动重建这个独立候选。

本目录是 J2（Lankershim Boulevard / Campo de Cahuenga Way / Universal Hollywood Drive）的可加载路网草案。用于查看、核对车道及转向，不是已经验证的标定场景。

在 `C:\Users\wzy\Desktop\input\input` 的 PowerShell 中运行：

```powershell
sumo-gui -c .\j2_sumo\j2.sumocfg
```

如果只检查道路、车道和连接，可打开 NETEDIT：

```powershell
netedit -s .\j2_sumo\j2.net.xml
```

打开后没有车辆是正常的：本步没有创建真实到达、初始车辆或测试车辆需求。信号全部为红灯占位，不是实际配时。若命令行出现 `Missing green phase`，原因是显式全红占位；不得据此将占位信号解释为真实控制条件，也不要用这版输出标定误差。

## 文件用途

| 文件 | 用途 |
| --- | --- |
| j2.net.xml | 已生成、供 SUMO / NETEDIT 打开的路网 |
| j2.sumocfg | 加载路网的配置，无车辆需求 |
| j2.view.xml | GUI 显示设置 |
| j2.nod.xml | 节点、外边界和临时路口裁切形状 |
| j2.edg.xml | 道路、车道和几何草案 |
| j2.con.xml | 明确指定的车道连接 |
| j2.tll.xml | 20 个连接全部红灯的占位程序 |
| lane_mapping.csv | 42 条普通车道与 NGSIM 车道编号对照，含不同道路段 |
| turn_connections.csv | J2 的 20 条车道连接及 SUMO linkIndex |
| rebuild.ps1 | 用上述 XML 源文件重新生成路网 |

源文件修改后可在 PowerShell 中执行 `& .\j2_sumo\rebuild.ps1`；若本机脚本执行策略不允许，可直接将该文件中的 netconvert 命令复制到终端执行。不要手工改生成的 net.xml 后又误用旧源文件覆盖。

## 当前不能视为已完成的内容

- 真实停车线、精确路缘、车道宽度、转向车道渐变段仍待确认；J2 的 y=107/148 和 x=±18 是裁切草案。
- 南侧左转车道从 y≈50 展开、北侧第二左转车道从 y≈240 展开、北侧右转车道从 y≈174 展开，均是待核实几何；不是已经测量的准确渐变位置。北侧双左转长度参考历史图约 300 ft，但不作为已配准成果。
- 西／东侧普通进口边约 2／4 m，沿用 V0 观察接口，不足以模拟完整上游排队；不在本步擅自扩展边界或补造到达。
- 北臂范围中的车库出入口 104/204 尚未建模，不得假定整段没有侧向交通。
- 东侧右转的渠化岛、独立连接／overlap 信号关系尚未精确还原，暂以 J2 内连接表达其拓扑。
- 左右转的具体目标车道配对为草案；历史转向存在不等于每一条 lane-to-lane 配对已经验证。
- 没有真实信号时间、实际到达或初始车辆。速度上限 13.89 m/s、车道宽 3.0 m 为构网占位，不能称为历史限速或测量宽度。

详细说明：[路网映射说明](../../../docs/reports/stage_b/stageB_05_J2_sumo_network_mapping.md)。

## V1 车道核查修订

东西出口已从错误的两道修正为三道，北进口双左转的东出口目标车道已修正，并新增一条南进口左转的西出口备选落点。当前 11 个普通道路段、42 条普通车道、20 条 J2 连接。V0 原文件保留在 `backup_v0.zip`。详细结果见 [逐项核查报告](../../../docs/reports/stage_b/stageB_06_J2_lane_and_connection_check.md)。图 11 是 V0 历史图，当前请看 [图 12](../../../docs/figures/12_J2_lane_check_revision_v1.png)。
