from glob import glob
from setuptools import find_packages, setup

PACKAGE = 'land_clearance_real'
setup(
    name=PACKAGE,
    version='0.1.0',
    packages=find_packages(exclude=('test', 'test.*')),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE]),
        ('share/' + PACKAGE, ['package.xml', 'README.md']),
        *[('share/' + PACKAGE + '/' + directory, glob(directory + '/*'))
          for directory in ('config', 'models', 'launch')],
    ],
    install_requires=['setuptools', 'PyYAML', 'numpy'],
    zip_safe=False,
    maintainer='iCAN Team',
    maintainer_email='team@example.com',
    description='Real-robot safety foundation derived from the team main baseline',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'competition_node=land_clearance_real.competition_node:main',
        'velocity_guard=land_clearance_real.velocity_guard:main',
    ]},
)
