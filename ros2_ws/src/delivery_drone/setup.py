from glob import glob

from setuptools import setup

package_name = 'delivery_drone'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{package_name}']),
        (f'share/{package_name}', ['package.xml']),
        (f'share/{package_name}/launch', glob('launch/*.launch.py')),
        (f'share/{package_name}/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics Summer Project team',
    maintainer_email='maintainer@example.com',
    description='PX4 offboard missions, over MAVROS, for the Pixhawk delivery drone.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            f'{name} = {package_name}.{name}:main'
            for name in (
                'waypoint_mission',
                'dynamic_waypoints',
                'global_waypoints',
                'pick_and_place',
                'aruco_spiral_search',
            )
        ],
    },
)
