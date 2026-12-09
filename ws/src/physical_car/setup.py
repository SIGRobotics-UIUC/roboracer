from glob import glob
from setuptools import setup
setup(name='physical_car', version='0.1.0', packages=['physical_car'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/physical_car']),
                  ('share/physical_car', ['package.xml']),
                  ('share/physical_car/launch', glob('launch/*.py')),
                  ('share/physical_car/config', glob('config/*'))],
      install_requires=['setuptools'], entry_points={'console_scripts': [
          'command_gate = physical_car.command_gate:main',
          'localization_gate = physical_car.localization:main',
          'low_speed_experiment = physical_car.low_speed_node:main',
          'build_raceline = physical_car.plan:main']})
