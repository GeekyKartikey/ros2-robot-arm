from glob import glob
from setuptools import find_packages, setup

package_name = 'robot_arm_teleop'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nlmehmet',
    maintainer_email='259554289+nlmehmet@users.noreply.github.com',
    url='https://github.com/nlmehmet/ros2-robot-arm',
    description='Joystick command translation for the reference arm simulation.',
    license='Apache-2.0',
    entry_points={'console_scripts': ['sim_joystick = robot_arm_teleop.sim_joystick:main']},
)
