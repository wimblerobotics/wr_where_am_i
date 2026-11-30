# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""Install the wr_where_am_i package."""

from glob import glob

from setuptools import find_packages, setup

PACKAGE = 'wr_where_am_i'

setup(
    name=PACKAGE,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PACKAGE}']),
        (f'share/{PACKAGE}', ['package.xml']),
        (f'share/{PACKAGE}/config', glob('config/*.yaml')),
        (f'share/{PACKAGE}/launch', glob('launch/*.py')),
        (f'share/{PACKAGE}/examples', glob('examples/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Mike Wimble',
    maintainer_email='mike@wimblerobotics.org',
    description='Whole-map lidar search that tells whether AMCL is in the right place.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'where_am_i = wr_where_am_i.where_am_i:main',
        ],
    },
)
