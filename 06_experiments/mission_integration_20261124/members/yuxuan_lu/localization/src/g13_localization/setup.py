from glob import glob
from setuptools import setup
setup(name='g13_localization', version='0.1.0', packages=['g13_localization'],
 data_files=[('share/ament_index/resource_index/packages', ['resource/g13_localization']),
 ('share/g13_localization', ['package.xml']),
 ('share/g13_localization/launch', glob('launch/*.launch.py')),
 ('share/g13_localization/config', glob('config/*'))],
 install_requires=['setuptools', 'numpy'], zip_safe=True,
 maintainer='Yuxuan Lu', maintainer_email='group13@example.invalid',
 description='Measured wheel odometry and timestamped equipment-sign mapping',
 license='Proprietary', entry_points={'console_scripts':[
 'wheel_odometry = g13_localization.wheel_odometry:main',
 'target_mapper = g13_localization.target_mapper:main',
 'trace_recorder = g13_localization.trace_recorder:main',
 'observation_markers = g13_localization.observation_markers:main']})
