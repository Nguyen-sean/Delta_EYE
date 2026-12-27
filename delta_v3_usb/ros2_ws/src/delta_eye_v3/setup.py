from setuptools import setup

name = 'delta_eye_v3'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', ['config/vor.yaml']),
        ('share/' + name + '/launch', ['launch/vor.launch.py']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': ['vor_node = delta_eye_v3.vor_node:main',
                                      'dieu_khien = delta_eye_v3.dieu_khien:main']},
)
