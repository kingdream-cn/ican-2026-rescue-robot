import os
from glob import glob
from setuptools import find_packages, setup

PACKAGE = 'land_clearance_real'


def _data_files_for(root):
    entries = {}
    for path in sorted(glob(root + '/**/*', recursive=True)):
        if os.path.isfile(path):
            dest = 'share/' + PACKAGE + '/' + os.path.dirname(path)
            entries.setdefault(dest, []).append(path)
    return list(entries.items())


setup(
    name=PACKAGE,
    version='0.1.0',
    packages=find_packages(exclude=('test', 'test.*')),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE]),
        ('share/' + PACKAGE, ['package.xml', 'README.md']),
        *_data_files_for('config'),
        *_data_files_for('models'),
        *_data_files_for('launch'),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=False,
    maintainer='kingdream-cn',
    maintainer_email='kingdream-cn@users.noreply.github.com',
    description='Offline autonomous ROS 2 land-clearance rescue robot stack',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'competition_node=land_clearance_real.competition_node:main',
        'velocity_guard=land_clearance_real.velocity_guard:main',
        'vision_node=land_clearance_real.vision:main',
        'camera_info_pub=land_clearance_real.camera_info_pub:main',
    ]},
)
