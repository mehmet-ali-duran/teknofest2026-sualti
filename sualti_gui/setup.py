from setuptools import find_packages, setup

package_name = 'sualti_gui'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='malid',
    maintainer_email='derinmavirobotik@gmail.com',
    description='Su alti araci manuel kontrol arayuzu',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'sualti_gui = sualti_gui.main:main',
        ],
    },
)
