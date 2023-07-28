from setuptools import setup
import os
from glob import glob

package_name = 'my_box_bot_fleet_adapter'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'robot_api_server_basics=my_box_bot_fleet_adapter.robot_api_server_basics:main',
            'robot_api_server=my_box_bot_fleet_adapter.robot_api_server:main',
            'fleet_adapter=my_box_bot_fleet_adapter.fleet_adapter:main',
            'robot_api_server_barista=my_box_bot_fleet_adapter.robot_api_server_barista:main',
            'robot_api_server_boxcleaner=my_box_bot_fleet_adapter.robot_api_server_boxcleaner:main',
        ],
    },
)
