
from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'robot_mission'


def install_tree(root, suffixes):
    # 폴더 구조까지 그대로 복사해야 설치한 뒤에도 xacro가 하위 폴더 파일을 찾음.
    for folder, _, names in os.walk(root):
        files = [
            os.path.join(folder, name) for name in sorted(names)
            if name.lower().endswith(suffixes)
        ]
        if files:
            yield os.path.join('share', package_name, folder), files


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    # 어떤 폴더를 install로 복사할지! -> 웹이라면 Vite가 public 폴더를 dist로 그대로 복사하는 것과 같음.
    # (install은 안드로이드로 따지면 APK, 웹으로 따지면 dist) -> build하면 log, install, build폴더 생성됨.
    # 그래서 즉 src수정들어갈 때 마다 colcon build다시 해야 바뀐 내용이 실행스크립트에 포함됨.
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*')),
        *install_tree('urdf', ('.xacro', '.urdf')),
        *install_tree('meshes', ('.dae', '.stl', '.md')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        # rviz폴더 만든 후에 해당 줄을 추가함. -> 빌드에 포함시킬 파일 목록인 것임.
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='jominsu',
    maintainer_email='whalstn9@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'arm_goto = robot_mission.arm_goto:main',
            'arm_gripper = robot_mission.arm_gripper:main',
            'pick = robot_mission.pick:main',
        ],
    },
)
