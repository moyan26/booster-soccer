from setuptools import find_packages, setup

package_name = 'booster_brain'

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
    description='Decision-making engine for Booster K1 RoboCup soccer',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'brain_node = booster_brain.brain_node:main',
            'strategy_manager = booster_brain.strategy_manager:main',
        ],
    },
)
