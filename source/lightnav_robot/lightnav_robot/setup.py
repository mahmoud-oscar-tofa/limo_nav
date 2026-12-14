from glob import glob

from setuptools import find_packages, setup

package_name = 'lightnav_robot'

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
    maintainer='LIMO-NAV team',
    maintainer_email='todo@todo.todo',
    description="LightNav-0's robot stack set up for the LIMO",
    license='Apache-2.0',
    entry_points={'console_scripts': ['vln_mode = lightnav_robot.vln_mode:main']},
)
