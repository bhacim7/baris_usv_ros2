from glob import glob

from setuptools import find_packages, setup

package_name = 'usv_nodes'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml') + glob('config/*.rviz')),
        ('share/' + package_name + '/config/boats', glob('config/boats/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='bhacim7',
    maintainer_email='barishacim@gmail.com',
    description="The USV's ROS 2 nodes; they run on the boat and, unchanged, in simulation",
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'fc_bridge = usv_nodes.fc_bridge:main',
            'heading_source = usv_nodes.heading_source:main',
            'navigator = usv_nodes.navigator:main',
            'mapper = usv_nodes.mapper:main',
            'perception = usv_nodes.perception:main',
            'telemetry_bridge = usv_nodes.telemetry_bridge:main',
        ],
    },
)
