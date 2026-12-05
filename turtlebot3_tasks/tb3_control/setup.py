from setuptools import find_packages, setup

package_name = 'tb3_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Frans Paloranta',
    maintainer_email='frans.paloranta@tuni.fi',
    description='Control scripts for turtlebot 3 robot',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'goforward = tb3_control.ros2_goforward:main',
            'goto_goal = tb3_control.gotogoal:main',
            'follow_waypoints = tb3_control.follow_waypoints:main',
        ],
    },
)
