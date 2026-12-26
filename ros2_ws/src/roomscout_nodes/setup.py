from setuptools import find_packages, setup

package_name = 'roomscout_nodes'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='RoomScout',
    maintainer_email='dev@roomscout.local',
    description='Custom autonomy and safety nodes for RoomScout',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'safety_node = roomscout_nodes.safety_node:main',
            'clearance_logger = roomscout_nodes.clearance_logger:main',
            'explorer_node = roomscout_nodes.explorer_node:main',
            'mission_node = roomscout_nodes.mission_node:main',
        ],
    },
)