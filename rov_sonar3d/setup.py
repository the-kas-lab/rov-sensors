import os
from glob import glob
from setuptools import setup

package_name = 'rov_sonar3d'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name, 'sonar3d_mock'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*'))),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Gesem Mejia',
    maintainer_email='gesemgudino@gmail.com',
    description='ROS 2 driver and mock for the Water Linked Sonar 3D-15 imaging sonar',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'sonar3d_node = rov_sonar3d.sonar3d_node:main',
            'sonar3d_cloud_node = rov_sonar3d.sonar3d_cloud_node:main',
            'sonar3d_mock = sonar3d_mock.__main__:main',
        ],
    },
)
