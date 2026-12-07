# J2 历史路网建立报告

完成日期：2026-10-31。本次将选定J2建立为基于NGSIM官方历史几何资料、可在SUMO打开的工程重建路网。与之前仅靠示意图和轨迹拟合的V1分开保存，旧目录不覆盖。

**当前路网：[j2_historical](../../../src/reconstruction/network/README.md)**。已经建立四臂道路、车道、转向和北臂车库口，并加载可配准历史影像／标线。真实需求、信号时间和初始车辆尚未配置；不宣称精确恢复了录像当天每个路缘和导流线。

## 1. 本次实际取得的数据

来源：[美国交通部官方NGSIM旧版配套包](https://data.transportation.gov/api/views/8ect-6jqj/files/0bfd5672-08e8-4a89-929f-10ecf25bad22?download=true)，官方资料入口可从 [Data.gov NGSIM目录](https://catalog.data.gov/dataset/next-generation-simulation-ngsim-vehicle-trajectories-and-supporting-data)追溯。

外包144,875,847字节，整包下载在约74.7MB处断流。本次使用服务器支持的Range分段读取，恢复了CAD/GIS子包，并补齐正射影像子包。**三个所用子ZIP都通过CRC校验；不是宣称截断的外ZIP完整。**

| 材料 | 实际保留位置 | 内容及用途 |
| --- | --- | --- |
| 历史CAD | [LA-UniversalCity.DWG](../../../data/external/historical_geometry/LA-UniversalCity.DWG) | 官方原文件；与GIS对照，不手工改原DWG |
| CAD可读转换 | [LA-UniversalCity.dxf](../../../data/external/historical_geometry/LA-UniversalCity.dxf) | 用本机已安装AutoCAD命令行导出，便于复核实体和图层 |
| CAD图例 | [LA-UniversalCity-legend.jpg](../../../data/external/historical_geometry/LA-UniversalCity-legend.jpg) | 图层154=Lane Striping，150=Edge of Travelled Way；图例列出100不等于数据实际具有100 |
| GIS图层 | [LA-UniversalCity.shp](../../../data/external/historical_geometry/LA-UniversalCity.shp)，同目录`.shx`、`.dbf` | 原始3483条线要素；含154标线、150部分行车道边缘及图框／测量注记；没有完整路缘100图层 |
| 官方历史正射影像J2裁切 | [J2_original_ortho_crop.png](../../../data/external/historical_geometry/J2_original_ortho_crop.png)、同名`.pgw` | 从校验通过的845,098,820字节TIFF裁切，保留原像素及外部坐标；不以2026影像代替 |
| 路网坐标下的影像 | [J2_orthorectified.png](../../../data/external/historical_geometry/J2_orthorectified.png) | 旋转／重采样到新路网坐标，作为SUMO底图；不是额外实拍照片 |
| 来源与校验 | [sources_and_validation.json](../../../data/external/historical_geometry/sources_and_validation.json) | 来源、CRC结论、保留文件SHA-256及拍摄日期未知的说明 |

只保留J2相关裁切和直接用于几何的CAD/GIS。845MB整幅TIFF、完整临时压缩缓存、无关图层／索引、DTM、其他路口资料及安装在临时目录的分析依赖，在成果核对后清理；本项目构网脚本不依赖它们。

### 影像年代与精度不能夸大

该影像是官方NGSIM历史配套资料，但TIFF没有拍摄日期标签，不能证明与2005-06-16录像同一天。配套世界文件实测像元为**0.5 US survey ft，约0.1524 m**；与说明文字中提及的0.25 ft不一致，以实际文件为准。显示图输出0.125 m/像素是插值，不会提高原始分辨率或测绘精度。

## 2. 坐标配准

GIS和轨迹`global_x/global_y`都处于约(6452090,1873189)的同量级坐标，直接使用其共同全球坐标对齐。采用米／美制测量英尺换算`1200/3937`，旋转使主路近似朝上，再平移到便于阅读的路网坐标。

```text
SUMO_xy = (global_xy_ft − global_origin_ft) × matrix + sumo_offset_m
```

矩阵及原点保存于 [coordinate_transform.json](../../../configs/network/coordinate_transform.json)，约定行向量右乘。旋转矩阵保距，未用任意拉伸把图强行压到轨迹。把全球点按EPSG:2229（NAD83 California V US survey feet）换算，经纬度约为(-118.3621194,34.1390697)，位置与J2一致；原始GIS无`.prj`，元数据仍存在Zone5/ZoneIII文字冲突，故本报告保留该坐标系判定依据，不假称取得了原始投影定义文件。构网本身依靠同一全球坐标，不依赖浏览器地图配准。

**新SUMO坐标不等于旧local_x/y×0.3048。** 原local坐标沿道路定义，不能用全域一套刚体精确代替；局部仿射试验的中位差约0.71m、P95约1.22m。这不是新全球坐标与GIS的对齐残差，而是证明不能继续把旧局部断面数值直接复制到新网络。

因此旧南进口y=60/107的事件表保持原始口径，不自动改成新SUMO同名y断面；下一步输入／评价落点应使用全球坐标转换后重新确认。

## 3. 实际建立的道路

| 对象 | 实现 |
| --- | --- |
| 主路几何 | 按全球坐标轨迹与GIS标线拟合弯曲道路，不再用旧local轴直接假定所有道路垂直 |
| 近J2进口 | 南5、北6、西3、东3车道；保留历史左转、直行、右转及共享转向关系 |
| 四侧出口 | 各3车道，延续V1纠正后的编号对应 |
| 南侧左转展开 | 按135ft量级和影像／标线，在新y≈65建立展开；不是沿用旧草案y≈50当真值 |
| 北侧双左转 | 不把上游误码／提前变更的11/12代码当成凭空多出的物理车道；上游3个主车道，到车库口附近合并展开为5道，部分渐变被概化 |
| 北侧右转31 | 在新y≈174展开，结合影像与轨迹范围定位，近口门形成6道 |
| 东西支路 | 影像人工量取中心线，西至x=−80、东至x=60，普通进口长度约55m／40m量级，不再是旧版2m／4m桩头 |
| 北臂车库口104/204 | 在新y≈225设置独立优先路口、出入各一道，支持主路两方向进出；不是J2信号的一部分 |
| 中央边缘／标线 | 从GIS150/154转换为SUMO显示要素，并可与影像直接叠加复核 |
| 信号 | J2仍是全红占位；不把未通过核验的历史信号候选搬到新几何 |

当前14条普通有向边、46条分段普通车道；46不是进口车道总数。J2有20条受控连接，另有车道展开和车库口连接。

### 路口端线与内部曲线的证据等级

南侧GIS要素2358是一条横向标线，端点约(0.716,106.880)—(16.620,105.562)；北侧2485约(−18.479,147.391)—(9.908,147.401)，另有2484横线约y=141.1。结合影像及排队位置，采用前两者约束主路口门的几何裁切，较旧矩形边缘有直接历史依据。

这些要素原属性只写Lane Striping，没有单独的“stopline”语义；北侧还涉及人行横道边缘。因此它们是**影像支持的口门／停止位置识别**，不是已取得工程竣工图确认的法定停车线。东西侧端线由影像量取，位置不确定性更大。

内部连接由SUMO在口门之间生成；右转曲线表达影像中可辨的走向，但没有把模糊区域擅自画成实体渠化岛或独立控制节点。具体车道宽、渐变、目标车道许可仍含工程概化，不能称为厘米级还原。

## 4. 核查结果

- 官方子包CRC均通过；保留文件有SHA-256，可追溯到官方地址。
- 生成网络成功，无断开的普通车道警告；所有普通车道长度为正。
- 四进口三转向12条路线，以及车库口四类进出路线，共**16种路径均通过duarouter检查**。
- SUMO加载配置及标线成功；0—1s空场景检查通过。全红程序产生预期`Missing green phase`警告，并非真实配时验收。
- [影像与SUMO叠加图](../../figures/14_J2_historical_imagery_and_sumo_lane_overlay.png)由实际导出的网络绘制，包含全部普通车道与节点内部连接。
- [主路进口几何复核](../../../outputs/statistics/J2_historical_network_main_approach_geometry_review.csv)：近口门各车道横向差中位约0.058—0.312m，P95约0.283—1.133m。样本来自完整S1且同时参与拟合，**只是拟合一致性检查，不是独立测绘精度或跨时段验证**；没有据此宣称整个路网误差小于1m。

![历史影像与SUMO车道叠加](../../figures/14_J2_historical_imagery_and_sumo_lane_overlay.png)

## 5. 范围变化与后续输入

本次为真实道路几何建立扩展了东西支路空间，并加入车库口。几何能从航片恢复，不表示摄像机外的到达时刻也已获得。新西界−80／东界60尚无完整实测输入；不得把旧−20／22处时刻当成新边界进入时刻，也不得为凑需求删除内部首次出现车辆。

南北范围仍不包含J1/J3全部节点，J1回堵、南侧队尾及新范围的初始车辆仍需单独处理。当前没有配置车流、初始车辆、真实信号、旅行时间或排队评价器。

## 6. 打开与重建

```powershell
sumo-gui -c "C:\Users\wzy\Desktop\input\input\src\reconstruction\network\j2.sumocfg"
```

配置将加载历史底图和GIS标线；如只想看道路结构，可在GUI显示设置中关闭底图。用NETEDIT查看：

```powershell
netedit -s "C:\Users\wzy\Desktop\input\input\src\reconstruction\network\j2.net.xml"
```

构网源文件和 [build_network.py](../../../src/reconstruction/network/build_network.py)已保留，修改后用Python重建。普通构网只需标准库和已安装的SUMO；影像重采样是本次准备步骤，不会在每次构网时重新下载或安装依赖。

这版已达到“基于官方历史几何资料建立、可查看和继续配置的真实地点工程模型”，不是“所有历史几何和运行条件均已精确核实”。后续应先以该模型复核断面与车辆映射，再独立解决信号和输入，不将旧候选运行条件未经检查直接套用。

技术格式依据：[SUMO背景影像设置](https://sumo.dlr.de/docs/sumo-gui.html)、[PlainXML构网](https://sumo.dlr.de/docs/Networks/PlainXML.html)。
