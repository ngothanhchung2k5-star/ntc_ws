import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'mecanum_apf'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*.launch.py'))),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ngothanhchung',
    maintainer_email='ngothanhchung@todo.todo',
    description='APF controller package for Mecanum robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'apf_node = mecanum_apf.apf_node:main',
        ],
    },
)