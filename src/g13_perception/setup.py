from glob import glob
from setuptools import find_packages, setup

package_name = 'g13_perception'
setup(
    name=package_name, version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Group 13', maintainer_email='group13@example.invalid',
    description='Visual sign detection and camera-relative pose', license='Proprietary',
    entry_points={'console_scripts': ['sign_detector = g13_perception.sign_detector:main']},
)
