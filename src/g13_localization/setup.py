from glob import glob
from setuptools import find_packages, setup

package_name = 'g13_localization'
setup(
    name=package_name, version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Group 13', maintainer_email='group13@example.invalid',
    description='Measured-wheel odometry and target map transforms', license='Proprietary',
    entry_points={'console_scripts': ['wheel_odometry = g13_localization.wheel_odometry:main', 'target_mapper = g13_localization.target_mapper:main']},
)
