from setuptools import setup
from glob import glob

# 提交包：只放比赛运行必需的节点、规则和地面图片模板。
# pictures/* 会安装到 share/land_clearance_mission/pictures，供 vision.py 读取；
# 平台只上传 src.zip，所以模板必须放在功能包内部（不能再引用工作空间根目录）。
setup(
    name='land_clearance_mission',
    version='1.1.0',
    packages=['land_clearance_mission'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/land_clearance_mission']),
        ('share/land_clearance_mission', ['package.xml']),
        ('share/land_clearance_mission/pictures', glob('pictures/*')),
        ('share/land_clearance_mission/targets', glob('targets/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    license='Apache-2.0',
    maintainer='Team',
    maintainer_email='team@example.com',
    description='iCAN 陆地障碍物清除任务：导航、识别、射击与返航',
    entry_points={
        'console_scripts': [
            'competition_node=land_clearance_mission.competition_node:main',
            'competition_vision=land_clearance_mission.vision:main',
            'velocity_guard=land_clearance_mission.velocity_guard:main',
        ],
    },
)