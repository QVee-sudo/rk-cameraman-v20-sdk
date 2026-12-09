from pathlib import Path
from xml.etree import ElementTree

from setuptools import setup

package_name = "rk_cameraman_visual_follow"
manifest = ElementTree.parse(Path(__file__).with_name("package.xml")).getroot()
maintainer = manifest.find("maintainer")

setup(
    name=package_name,
    version=manifest.findtext("version"),
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/visual_follow.launch.py", "launch/record_acceptance.launch.py"]),
        (f"share/{package_name}/config", ["config/open_follow_route.json", "config/box_follow_route.json"]),
        (f"share/{package_name}/rviz", ["rviz/visual_follow.rviz"]),
    ],
    install_requires=["setuptools"],
    maintainer=maintainer.text,
    maintainer_email=maintainer.attrib["email"],
    description=manifest.findtext("description"),
    license=manifest.findtext("license"),
    entry_points={"console_scripts": [
        "visual_gimbal_tracker = rk_cameraman_visual_follow.gimbal_tracking_node:main",
        "person_teleop = rk_cameraman_visual_follow.person_teleop:main",
    ]},
)
