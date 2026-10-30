from glob import glob
from setuptools import find_packages, setup

package_name = 'g13_exploration'
setup(
    name=package_name, version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Group 13', maintainer_email='group13@example.invalid',
    description='Frontiers and exploration inspection mission control', license='Proprietary',
    entry_points={'console_scripts': ['mission_controller = g13_exploration.mission_controller:main']},
)
