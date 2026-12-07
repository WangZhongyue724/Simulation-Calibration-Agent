# J2 路网建模：数据内容、实际用途与来源

整理日期：2026-10-31。对象为当前 `src/reconstruction/network`，旧 `archive/legacy/j2_sumo` 是早期草案。

当前路网主要依据 **NGSIM轨迹＋官方历史GIS标线＋官方历史正射影像＋历史路口图与报告** 建立。OSM只作地理位置及道路名称参考；本版没有把 `map.osm` 导入netconvert，也没有采用其现代车道数、转向或限速作为2005年的真值。构网脚本实际读取的是已经整理的几何JSON、历史标线JSON及旧版已核查的J2连接。

## 一、数据与实际作用

| 数据及本地文件 | 数据内容 | 当前路网实际使用的信息 | 来源与限制 |
| --- | --- | --- | --- |
| [车辆轨迹](../../../data/raw/trajectories.csv) | 逐车逐帧位置、时间、车道、区域、方向、转向等 | `global_x/global_y`用于主路车道中心与弯曲形状；`lane_id`辅助车道对应；车辆与帧／时间标识用于串联轨迹及区分录像段；`o_zone/d_zone`、位置运动、方向／转向字段用于来向、去向和连接核查 | 项目原有NGSIM Lankershim轨迹文件；此CSV的准确下载URL、导出过程尚未补记。几何核查使用完整S1，不仅限08:30—08:35。轨迹编号有误差，不直接等同合法车道连接 |
| [字段说明](../../../data/external/references/Lankershim_Blvd_Metadata_Documentation.pdf) | 字段含义、编号、坐标与单位 | 解释轨迹和区域／车道代码，指导坐标单位换算 | [美国交通部官方字段说明附件](https://data.transportation.gov/api/views/8ect-6jqj/files/38de7132-edbb-44ea-b9c5-c53b33317ee5?download=true)。文内坐标分区文字存在不一致，不能省略核实 |
| [历史GIS](../../../data/external/historical_geometry/LA-UniversalCity.shp)，同目录.shx/.dbf | 3483条线要素，含ID、LAYER等属性 | 154层Lane Striping用于标线、车道分隔与横向口门线；150层Edge of Travelled Way辅助中央边缘和部分行车道边缘。转换后作为几何约束及SUMO可视标线 | 官方旧版配套包GIS子包；无原始.prj，没有完整100路缘图层。属性没有独立stopline语义，横线不能自动认定为法定停车线 |
| [历史CAD](../../../data/external/historical_geometry/LA-UniversalCity.DWG)、[DXF转换](../../../data/external/historical_geometry/LA-UniversalCity.dxf)、[图例](../../../data/external/historical_geometry/LA-UniversalCity-legend.jpg) | 历史线划几何及图层解释 | 与GIS对照，解释154／150等图层；构网直接使用整理后的GIS几何，并非把DWG独立导入SUMO | 官方旧版包CAD子包；DXF由本机AutoCAD导出。CAD和GIS是相互对应的资料，不能当作两次独立测绘验证 |
| [历史正射影像J2原像素裁切](../../../data/external/historical_geometry/J2_original_ortho_crop.png)、同名.pgw；[校正底图](../../../data/external/historical_geometry/J2_orthorectified.png) | 道路、可见标线、中央分隔及车库口的历史影像 | 人工量取东西支路中心、车库出入口和部分道路形状；观察车道展开与口门；旋转重采样后在SUMO中叠加检查 | 官方旧版包aerial子包，子ZIP CRC通过。实际世界文件像元0.5US survey ft，约0.1524m；拍摄日期未注明，不保证与录像同一天。底图重采样不增加测量精度 |
| [历史分析报告](../../../data/external/references/data-analysis-report-0830-0845.pdf)、[研究区示意图](../../figures/study_area_historical_road_sketch.png) | 路口位置与名称、车道编号和转向功能 | Figure 2辨认J1—J4；Figure 4核对J2各侧编号；Table 5核对进口转向功能，为连接设置提供依据 | 官方旧版包data-analysis子包；示意图由报告渲染。不是精确按比例的测绘图 |
| [J2历史路口图](../../../data/external/signal_archive/int088.JPG) | 控制器088对应路口的车道、箭头及控制布局 | 辅助核对四进口车道、出口车道、共享转向与右转走向 | 官方旧版包signal-timing/intersection-images。用于结构辨认，不能直接量取所有精确坐标 |
| [OSM地图](../../../data/raw/map.osm) | 经纬度节点、道路名称、道路类别、单行、车道、转向、限速等标签 | 只作位置和道路名称参考；没有从该文件直接生成当前路网几何或控制参数 | 文件头标明OpenStreetMap及贡献者；准确导出URL和时间待补记。当前地图不能替代2005年历史资料 |
| [历史配时表](../../../data/external/signal_archive/int088.pdf)、[RSM信号记录](../../../data/external/signal_archive/RSM088-061605.txt) | 历史控制相位、配时及运行记录 | 当前几何版未据此设置真实灯色时间；前期候选对时未通过，未移入本版 | 官方旧版包signal-timing子包。保留待后续对时，不能把“有文件”写成“已恢复真实信号” |

上述官方旧版包入口：[美国交通部NGSIM配套资料](https://data.transportation.gov/api/views/8ect-6jqj/files/0bfd5672-08e8-4a89-929f-10ecf25bad22?download=true)。本次恢复的几何文件及SHA-256见[来源与校验](../../../data/external/historical_geometry/sources_and_validation.json)。

## 二、OSM具体有哪些信息，哪些被采用

本地文件确实包含以下标签；“包含”不等于“用于当前建模”。下列way仅作为文件内容示例，不能据此认定整条路或J2口门具有同样属性。

| OSM信息 | 本地文件中的例子 | 当前使用情况 |
| --- | --- | --- |
| `name`道路名及节点位置 | Lankershim Boulevard、Campo de Cahuenga等 | 辅助定位和名称对照；名称也有历史报告支持 |
| `highway`道路类别 | `primary`等 | 未据此赋予SUMO道路等级或优先权 |
| `lanes`及分方向车道数 | way 405366764：`lanes=9`，forward=6，backward=3 | 未采用作2005年车道数；以历史图、影像和轨迹核对 |
| `turn:lanes:*` | 同一way：forward=`left|left|none|none|none|right` | 未直接转换为SUMO连接；使用历史功能表及轨迹连接核查 |
| `oneway` | Campo de Cahuenga的部分way标注`yes` | 未自动导入；SUMO有向边按历史路口结构建立 |
| `maxspeed` | 部分Lankershim道路段标注`35 mph` | 未采用为历史限速。当前主路13.89m/s、车库5.56m/s是模型占位参数 |

因此，报告中应写“OSM用于辅助地理定位，历史几何依据来自NGSIM配套资料”，不能写“使用OSM恢复了2005年的车道和信号”。

## 三、从原始资料到SUMO的对应关系

| 建模对象 | 主要依据 | 保存位置 |
| --- | --- | --- |
| 主路车道中心与走向 | 全球坐标轨迹＋GIS标线 | [geometry.json](../../../configs/network/geometry.json)→j2.edg.xml |
| 东西支路、车库口几何 | 历史正射影像人工量取／概化 | 同上 |
| 南5、北6、西3、东3的近口门车道配置及转向 | 历史图／功能表＋轨迹核查 | [lanes_and_evidence.csv](../../../outputs/statistics/lanes_and_evidence.csv)、j2.con.xml |
| GIS标线显示 | 154、150层转换 | historical_markings.json→historical_features.add.xml |
| 坐标转换 | GIS与轨迹共同全球坐标，米制换算及刚体旋转平移 | [coordinate_transform.json](../../../configs/network/coordinate_transform.json) |
| 路口内部连接曲线 | 显式车道连接＋SUMO生成 | j2.net.xml；曲线不是逐车实测路径 |
| 路网边界、渐变简化、车道宽与优先权 | 资料支持下的建模选择，部分仍为工程概化 | build_network.py、geometry.json、节点／边源文件 |
| 信号程序 | 当前仅全红占位 | j2.tll.xml，不是历史配时 |

宽度多数约3.1m，支路约3.2m，车库约3.0m，仍是估计／建模值；所有转向目标车道的合法性也未全部完成历史工程确认。当前边界不是观测得到的逐车到达来源，真实需求与初始车辆尚未配置。

完整几何依据及限制见[历史路网建立报告](../stage_b/stageB_08_J2_historical_network_build_report.md)。本表仅梳理数据来源，没有修改路网。
