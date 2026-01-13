from setuptools import setup
import os
from glob import glob

package_name = 'my_robot_driver'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pl',
    maintainer_email='pl@todo.todo',
    description='Driver Odom',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'odom_publisher = my_robot_driver.odom_node:main',
            'data_logger = my_robot_driver.data_logger:main',
        ],
    },
)
