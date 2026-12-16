from glob import glob
from pathlib import Path
from xml.etree import ElementTree

from setuptools import find_packages, setup

package_name = 'rk_cameraman_follow'
manifest = ElementTree.parse(Path(__file__).with_name('package.xml')).getroot()
maintainer = manifest.find('maintainer')

setup(
    name=package_name,
    version=manifest.findtext('version'),
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        ('share/'+package_name+'/launch', glob('launch/*.launch.py')),
        ('share/'+package_name+'/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    maintainer=maintainer.text,
    maintainer_email=maintainer.attrib['email'],
    description=manifest.findtext('description'),
    license=manifest.findtext('license'),
    entry_points={'console_scripts': [
        'follow_planner = rk_cameraman_follow.follow_node:main',
        'follow_bridge = rk_cameraman_follow.follow_bridge:main',
        'inference_server = rk_cameraman_follow.perception.inference_server:main',
    ]},
)
