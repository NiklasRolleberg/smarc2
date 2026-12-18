import glob
import os

from setuptools import find_packages, setup

package_name = 'fake_lolo'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob.glob('launch/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Niklas',
    maintainer_email='nrol@kth.se',
    description='Simulates the lolo AUV sensors in SIM or HARDWARE mode.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fake_lolo = fake_lolo.main:main',
        ],
    },
)
