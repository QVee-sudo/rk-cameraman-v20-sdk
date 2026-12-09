from pathlib import Path
from xml.etree import ElementTree

from setuptools import find_packages, setup

package_name = 'rk_cameraman_nav2'
manifest = ElementTree.parse(Path(__file__).with_name('package.xml')).getroot()
maintainer = manifest.find('maintainer')

setup(
    name=package_name,
    version=manifest.findtext('version'),
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/config', ['config/nav2_params.yaml']),
        (f'share/{package_name}/launch', ['launch/navigation_launch.py', 'launch/simulation_launch.py']),
        (f'share/{package_name}/rviz', ['rviz/avoidance.rviz']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    maintainer=maintainer.text,
    maintainer_email=maintainer.attrib['email'],
    description=manifest.findtext('description'),
    license=manifest.findtext('license'),
    entry_points={
        'console_scripts': [
            'avoidance_coordinator = rk_cameraman_nav2.avoidance_coordinator:main',
            'reference_path_publisher = rk_cameraman_nav2.examples.reference_path_publisher:main',
        ],
    },
)
