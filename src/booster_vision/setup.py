from setuptools import find_packages, setup

package_name = 'booster_vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Booster K1 Developer',
    maintainer_email='dev@booster.local',
    description='Vision system for Booster K1 - YOLO-based object detection',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ball_detector = booster_vision.ball_detector:main',
            'field_detector = booster_vision.field_detector:main',
            'robot_detector = booster_vision.robot_detector:main',
            'vision_fusion = booster_vision.vision_fusion:main',
        ],
    },
)
