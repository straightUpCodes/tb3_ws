from setuptools import find_packages, setup

package_name = 'autonomous_vacuum'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/nav2_launch.py']),
        ('share/' + package_name + '/config', ['config/nav2_params.yaml', 'config/ps5.yaml', 'config/room_params.yaml']),
        ('share/' + package_name + '/maps', ['maps/map.yaml', 'maps/keepout_map.yaml', 'maps/keepout_map.pgm', 'maps/map.pgm']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='fred',
    maintainer_email='fnast088@uottawa.ca',
    description='Autonomous vacuum',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'goto_room = autonomous_vacuum.autonomous_node:main_goto',
            'clean_room = autonomous_vacuum.autonomous_node:main_clean',
        ],
    },
)
