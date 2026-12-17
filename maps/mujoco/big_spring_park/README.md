# Big Spring Park 湖滨公园

按[安装与启动说明](../../../README.md#启动跟拍)准备模型和环境。在仓库根目录任选一条命令，两种布局共用机器人和人物网格，无需另下地图。复制场景时请保留相对目录结构。

```bash
# 简化版 park.xml，默认场景
ros2 launch rk_cameraman_bringup bringup.launch.py world:=big_spring_park

# 多障碍版 park_dense.xml
ros2 launch rk_cameraman_bringup bringup.launch.py world:=big_spring_park_dense
```

| [简化版](park.xml) | [多障碍版](park_dense.xml) |
| --- | --- |
| ![沿湖步道](../../../docs/images/lake-viewer.png) | ![入口路桩和右侧设施](../../../docs/images/lake-dense-viewer.png) |

两版从相同的湖边步道起步，湖在左侧。简化版适合对比直行和变速跟随。多障碍版保留原有布局，增加路桩、花池、绿篱和凉亭等设施。可先让人物穿过入口路桩，再向右绕过第一个花池，向左绕过第二个，观察三视图中的绕行路径和目标遮挡。

## 数据与许可

[© OpenStreetMap contributors](https://www.openstreetmap.org/copyright) · [ODbL 1.0](https://opendatacommons.org/licenses/odbl/1-0/) · [公园边界](https://www.openstreetmap.org/way/483327379) · [水面](https://www.openstreetmap.org/way/473065619)

本地图的地理数据及其派生数据库按 ODbL 1.0 提供。局部 X 轴向北、Y 轴向西。护栏、建筑高度、植被和家具的尺寸为仿真近似值。水面用于显示，无水体动力学。
