from glob import glob
import os

from setuptools import setup

package_name = 'manda_pct_scan_adapter'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='manda',
    maintainer_email='dev@manda-robot.invalid',
    description='manda 车体接入 PCT/SCAN 的最小数据适配层（离线验证用）',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lio_scan_adapter = manda_pct_scan_adapter.lio_scan_adapter:main',
            'pct_scan_nav_server = manda_pct_scan_adapter.nav_server:main',
        ],
    },
)
