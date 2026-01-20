from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'STM32_node'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='paul-sudo1023',
    maintainer_email='paul881023@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'stm_uart = STM32_node.stm_uart:main',
            'command_ui = STM32_node.command_ui:main',
            'data_log = STM32_node.data_log:main',
        ],
    },
)
