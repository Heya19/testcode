import xml.etree.ElementTree as ET
import pandas as pd


def parse_sumo_stats(file_path):
    """解析 SUMO 生成的 statistic-output XML 文件"""
    try:
        tree = ET.parse(file_path)
        root = tree.getroot()

        # SUMO 1.19+ 的 statistic-output 结构
        vehicles = root.find('vehicleTripStatistics')

        stats = {
            "count": int(vehicles.get('count')),
            "meanTravelTime": float(vehicles.get('duration')),
            "meanWaitTime": float(vehicles.get('waitingTime')),
            "meanTimeLoss": float(vehicles.get('timeLoss')),
            "meanSpeed": float(vehicles.get('speed'))
        }
        return stats
    except Exception as e:
        print(f"解析文件 {file_path} 出错: {e}")
        return None


def compare_results(shortest_xml, balanced_xml):
    # 解析数据
    s_stats = parse_sumo_stats(shortest_xml)
    b_stats = parse_sumo_stats(balanced_xml)

    if not s_stats or not b_stats:
        return

    # 准备对比表格
    data = {
        "指标 (单位: 秒/米)": ["处理车辆数", "平均旅行时间", "平均等待时间", "平均时间损失", "平均速度"],
        "最短路策略 (Shortest)": [
            s_stats['count'],
            f"{s_stats['meanTravelTime']:.2f}",
            f"{s_stats['meanWaitTime']:.2f}",
            f"{s_stats['meanTimeLoss']:.2f}",
            f"{s_stats['meanSpeed']:.2f}"
        ],
        "负载均衡策略 (Balanced)": [
            b_stats['count'],
            f"{b_stats['meanTravelTime']:.2f}",
            f"{b_stats['meanWaitTime']:.2f}",
            f"{b_stats['meanTimeLoss']:.2f}",
            f"{b_stats['meanSpeed']:.2f}"
        ]
    }

    df = pd.DataFrame(data)

    # 计算提升百分比
    improvement = (s_stats['meanTravelTime'] - b_stats['meanTravelTime']) / s_stats['meanTravelTime'] * 100

    print("\n" + "=" * 60)
    print("                疏散策略仿真对比报告")
    print("=" * 60)
    print(df.to_string(index=False))
    print("-" * 60)
    print(f"结果分析：负载均衡策略使车辆平均旅行时间提升了: {improvement:.2f}%")

    if improvement < 1 and s_stats['meanWaitTime'] < 5:
        print("提示：当前流量过低，建议增加疏散车辆数以观察更显著的优化效果。")
    print("=" * 60)


# 执行对比
if __name__ == "__main__":
    # 请确保这两个文件在运行前已由 SUMO 生成
    compare_results(".\\baseline\stats_shortest.xml", ".\\opt\stats_balanced.xml")