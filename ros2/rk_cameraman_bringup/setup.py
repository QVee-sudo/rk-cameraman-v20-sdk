from pathlib import Path
from xml.etree import ElementTree

from glob import glob
from setuptools import find_packages, setup

package_name = "rk_cameraman_bringup"
manifest = ElementTree.parse(Path(__file__).with_name("package.xml")).getroot()
maintainer = manifest.find("maintainer")

setup(
    name=package_name,
    version=manifest.findtext("version"),
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    tests_require=["pytest"],
    maintainer=maintainer.text,
    maintainer_email=maintainer.attrib["email"],
    description=manifest.findtext("description"),
    license=manifest.findtext("license"),
)
