import os
from glob import glob

from setuptools import setup

package_name = 'sualti_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'models', 'parkur_elemani'),
            glob('models/parkur_elemani/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Derin Mavi Robotik',
    maintainer_email='derinmavirobotik@gmail.com',
    description='TEKNOFEST 2026 Ileri Kategori sualtı simülasyon bringup paketi',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        ],
    },
)
