"""使用 SDK 的机器人、相机和人物生成罗马庭院 MJCF。"""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
BASE = HERE.parents[2] / "src/rk_cameraman_sim/assets/worlds/follow_room.xml"
# 单位 m。中轴两座矮花池间净宽 1.20，外围留出宽通道、连续弯和侧向绕行空间。
PLANTERS = [
    (-.8, 1.02, .42, .42), (-.8, -1.02, .42, .42),
    (-5.7, 3.8, .52, 1.05), (3.3, 3.35, 1.25, .43),
    (-4.2, -3.1, 1.05, .42), (4.6, -2.7, .52, 1.15),
    (7.95, 5.6, .43, .43), (7.95, -5.6, .43, .43),
    (-8.5, 5.6, .43, .43), (-8.5, -5.6, .43, .43),
]


def vector(values):
    return " ".join(f"{x:.6g}" for x in values)


def build(destination):
    tree = ET.parse(BASE)
    root = tree.getroot()
    root.set("model", "V20 Rome Courtyard")
    world, asset = root.find("worldbody"), root.find("asset")
    for element in root.iter():
        if element.get("file"):
            element.set("file", str((BASE.parent / element.get("file")).resolve()))
    for node in list(world):
        if node.get("name") not in ("base_link", "follow_person", "ground"):
            world.remove(node)
    for node in list(asset):
        if node.get("name") == "floor":
            asset.remove(node)
    for name in ("paving", "north", "east", "south", "west", "stone", "myrtle"):
        ET.SubElement(asset, "texture", name=name, type="cube" if name in ("stone", "myrtle") else "2d",
                      file=str(HERE / (name + ".png")))
        # 已烘焙的外墙和地面保留原照明，近处花坛仍参与场景光照。
        baked = name not in ("stone", "myrtle")
        ET.SubElement(asset, "material", name=name, texture=name, specular=".01",
                      emission=".35" if baked else ".08", texrepeat="1 1")
    ET.SubElement(asset, "texture", type="skybox", builtin="gradient", rgb1=".26 .52 .82",
                  rgb2=".91 .94 .99", width="256", height="1536")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(root, "statistic", center="0 0 1", extent="16")
    ET.SubElement(visual, "map", znear=".0015", zfar="4", shadowscale="1", fogstart="2", fogend="3")
    ET.SubElement(visual, "global", offwidth="1280", offheight="720")
    # 离屏深度与分割共用像素中心，避免多采样在花池轮廓处混合前后景。
    ET.SubElement(visual, "quality", offsamples="0", shadowsize="1024")
    ET.SubElement(visual, "headlight", ambient=".48 .48 .48", diffuse=".31 .31 .31", specular="0 0 0")
    ET.SubElement(world, "light", directional="true", pos="3 -2 7", dir=".38 .24 -1",
                  diffuse=".53 .50 .44", castshadow="true")
    world.find("geom[@name='ground']").attrib.update(size="11 8 .05", material="paving")
    world.find("body[@name='base_link']").set("pos", "-8 0 .291406668145")
    world.find("body[@name='follow_person']").set("pos", "-4.30 0 0")

    def box(name, center, size, **attributes):
        ET.SubElement(world, "geom", name=name, type="box", group="5",
                      pos=vector(center), size=vector(size), **attributes)

    # 本地 XY 面承载立面纹理，物理盒内表面与可见面重合。建筑外部不开放。
    for name, x, y, width, height, axes in [
        ("north", 0, 8.05, 22, 15, "1 0 0 0 0 1"),
        ("east", 11.05, 0, 16, 11.75, "0 -1 0 0 0 1"),
        ("south", 0, -8.05, 22, 15, "-1 0 0 0 0 1"),
        ("west", -11.05, 0, 16, 11.75, "0 1 0 0 0 1"),
    ]:
        center = x, y, height/2
        box(name, center, (width/2, height/2, .05), xyaxes=axes, material=name,
            contype="0", conaffinity="0")
        size = (.05, width/2, height/2) if x else (width/2, .05, height/2)
        box(name+"_wall", center, size, rgba="0 0 0 0")

    for x, y, a, b, name in ((0, 7.65, 11, .35, "north"), (0, -7.65, 11, .35, "south"),
                             (10.74, 0, .26, 7.3, "east"), (-10.74, 0, .26, 7.3, "west")):
        box(name+"_ledge", (x, y, .12), (a, b, .12), material="stone")
    for index, (x, y, a, b) in enumerate(PLANTERS):
        prefix = f"planter_{index}_"
        box(prefix+"foot", (x, y, .045), (a, b, .045), material="stone")
        box(prefix+"body", (x, y, .235), (a-.025, b-.025, .145), material="stone")
        box(prefix+"rim", (x, y, .415), (a, b, .035), material="stone")
        box(prefix+"hedge", (x, y, .54), (a-.038, b-.038, .09), material="myrtle")
    destination = Path(destination).resolve()
    destination.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(tree)
    tree.write(destination, encoding="utf-8", xml_declaration=True)
    return destination


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    print(build(parser.parse_args().destination))
