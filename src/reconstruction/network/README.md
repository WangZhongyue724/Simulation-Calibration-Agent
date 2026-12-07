# J2 历史几何路网（基于官方影像、CAD/GIS及轨迹重建）

本目录是当前推荐查看的路网，独立于旧 `archive/legacy/j2_sumo` 草案。新增了官方历史底图、GIS标线和可追溯坐标转换；不是现代OSM直接导入。

打开 SUMO：

```powershell
sumo-gui -c configs/network/j2.sumocfg
```

查看／编辑网络：

```powershell
netedit -s configs/network/j2.net.xml
```

SUMO配置自动加载历史影像背景和金色GIS标线。没有车辆、信号全红是正常的：本次完成道路几何，未配置真实需求或真实信号。`Missing green phase`是占位程序的已知警告。

## 文件

- `j2.net.xml`、`j2.sumocfg`：生成的网络及打开配置。
- `j2.nod.xml`、`j2.edg.xml`、`j2.con.xml`、`j2.tll.xml`：可修改、重新构网的源文件。
- `geometry.json`：拟合／量取的车道中心折线；部分道路为建模概化，不是原始测绘线。
- `historical_markings.json`、`historical_features.add.xml`：官方GIS历史标线的转换及显示。
- `coordinate_transform.json`：全球坐标到新SUMO坐标的刚体变换。
- [lanes_and_evidence.csv](../../../outputs/statistics/lanes_and_evidence.csv)：46 条分段普通车道的原编号参考与依据。
- [build_network.py](build_network.py) 从项目根目录运行 `python src/reconstruction/network/build_network.py`，使用 `configs/network/` 的源文件和归档中已核查的 20 条连接重建。可用 `--output` 指定试验目录。

## 范围和限制

14条普通有向边，46条分段普通车道；J2四进口车道数为南5、北6、西3、东3，四出口各3。北臂车库口为独立优先控制节点，不使用J2信号。支路向西至新坐标x=−80、向东至x=60，主路南至y=35、北至y=280，用于保留真实道路空间；**这些新位置尚无完整实测到达输入，不能把旧入口过线时刻直接搬到这里。**

新坐标来自全球测量坐标的旋转和平移，不等于旧 `local_x/y×0.3048`。旧断面必须转换／重新落点，不能直接复制同名x/y数值。

历史GIS包含标线和部分行车道边缘；支路中心、车库口及部分形状由官方航片人工量取。全宽车道展开、渐变、节点连接曲线及宽度仍有工程概化，不是厘米级测绘成果。相片未记录拍摄日期，不能证明与轨迹录像同一天。行人、信号杆、建筑和景观不作为本次交通路网必需对象。

完整依据、核查与未决项见 [历史路网建立报告](../../../docs/reports/stage_b/stageB_08_J2_historical_network_build_report.md)。
