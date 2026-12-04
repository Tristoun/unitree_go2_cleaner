from setuptools import setup
import os
from glob import glob

package_name = 'go2_mapping'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tristan',
    maintainer_email='tristan@tristanjean.com',
    description='SLAM Toolbox mapping for Unitree Go2 + Hesai XT16',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'odom_to_tf = go2_mapping.odom_to_tf:main',
            'cloud_to_scan = go2_mapping.cloud_to_scan:main',
        ],
    },
)
