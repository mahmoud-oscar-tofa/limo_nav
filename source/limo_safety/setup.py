from glob import glob

from setuptools import setup

package_name = 'limo_safety'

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
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'intervention_logger = limo_safety.intervention_logger:main',
            'cmd_vel_watchdog = limo_safety.cmd_vel_watchdog:main',
            'activate = limo_safety.activate:main',
            'stall_guard = limo_safety.stall_guard:main',
            'scan_guard = limo_safety.scan_guard:main',
        ],
    },
)
