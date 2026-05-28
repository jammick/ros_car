from setuptools import setup
from glob import glob

package_name = 'yahboomcar_ctrl'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'keyboard_teleop = yahboomcar_ctrl.keyboard_teleop:main',
        ],
    },
)
