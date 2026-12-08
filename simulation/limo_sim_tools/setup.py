from glob import glob

from setuptools import setup

package_name = 'limo_sim_tools'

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
    entry_points={
        'console_scripts': [
            'fake_perception = limo_sim_tools.fake_perception:main',
            'fake_user = limo_sim_tools.fake_user:main',
            'fake_vln = limo_sim_tools.fake_vln:main',
            'scene = limo_sim_tools.scene:main',
        ],
    },
)
