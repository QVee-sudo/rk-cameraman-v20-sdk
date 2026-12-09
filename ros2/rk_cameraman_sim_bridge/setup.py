from glob import glob
from pathlib import Path
from xml.etree import ElementTree

from setuptools import setup

package_name = 'rk_cameraman_sim_bridge'
manifest = ElementTree.parse(Path(__file__).with_name('package.xml')).getroot()
maintainer = manifest.find('maintainer')

setup(
    name=package_name,
    version=manifest.findtext('version'),
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', sorted(glob('launch/*.py'))),
    ],
    install_requires=['setuptools', 'rk-cameraman-sim>=0.2.0'],
    tests_require=['pytest'],
    maintainer=maintainer.text,
    maintainer_email=maintainer.attrib['email'],
    description=manifest.findtext('description'),
    license=manifest.findtext('license'),
    entry_points={
        'console_scripts': [
            'mujoco_bridge = rk_cameraman_sim_bridge.mujoco_bridge:main',
        ],
    },
)
