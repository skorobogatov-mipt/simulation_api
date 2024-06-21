from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'simulation_api'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch')),
        (os.path.join('share', package_name, 'config'), glob('simulation_api/*.json')),   
    ],
    install_requires=['setuptools', 'mujoco'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='litvinenko.vv@phystech.edu',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            f'simulation_headless = {package_name}.simulation_headless_node:main',
            f'simulation_with_gui = {package_name}.simulation_with_gui_node:main',
            f'to_websocket = {package_name}.ros2websocket_sender_node:main',
            f'from_websocket = {package_name}.ros2websocket_receiver_node:main',
        ],
    },
)
