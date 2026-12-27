from glob import glob

from setuptools import find_packages, setup

package_name = 'delta_eye_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='ROS 2 bridge to the Delta Eyes ESP32 master (firmware v1)',
    license='MIT',
    entry_points={
        'console_scripts': [
            'eye_bridge_node = delta_eye_bridge.eye_bridge_node:main',
        ],
    },
)
