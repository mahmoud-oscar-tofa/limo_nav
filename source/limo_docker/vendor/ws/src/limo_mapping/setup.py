from glob import glob

from setuptools import setup

package_name = 'limo_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': ['save_map = limo_mapping.save_map:main',
                                    'activate = limo_mapping.activate:main',
                                    'gyro_odom = limo_mapping.gyro_odom:main',
                                    'explore = limo_mapping.explore:main',
                                    'sessions = limo_mapping.sessions:main',
                                    'join_maps = limo_mapping.join_maps:main',
                                    'relocalize = limo_mapping.relocalize:main']},
)
