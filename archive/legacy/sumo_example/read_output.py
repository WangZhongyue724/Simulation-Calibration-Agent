from pathlib import Path
import xml.etree.ElementTree as ET

# 找到当前 Python 文件所在的文件夹
folder = Path(__file__).resolve().parent

# 指定需要读取的仿真结果文件
output_file = folder / "tripinfo.xml"

# 解析 XML，获取最外层节点
root = ET.parse(output_file).getroot()

# 找到所有车辆的行程记录
vehicles = root.findall("tripinfo")

# 打印车辆数量
print("完成车辆数：", len(vehicles))

if vehicles:
    # 提取每辆车的旅行时间和等待时间
    durations = [
        float(vehicle.attrib["duration"])
        for vehicle in vehicles
    ]
    waiting_times = [
        float(vehicle.attrib["waitingTime"])
        for vehicle in vehicles
    ]

    # 计算平均值
    average_duration = sum(durations) / len(vehicles)
    average_waiting = sum(waiting_times) / len(vehicles)

    print(f"平均旅行时间：{average_duration:.2f} 秒")
    print(f"平均等待时间：{average_waiting:.2f} 秒")

    # 打印前 3 辆车，方便与 XML 原文核对
    print("\n前 3 辆车的记录：")
    for vehicle in vehicles[:3]:
        print(
            "车辆编号：", vehicle.attrib["id"],
            "旅行时间：", vehicle.attrib["duration"],
            "等待时间：", vehicle.attrib["waitingTime"]
        )
else:
    print("文件中没有车辆行程记录，请确认仿真已正常完成。")