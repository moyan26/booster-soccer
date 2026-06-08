from setuptools import find_packages, setup

package_name = 'booster_comm'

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
    description='Team communication for Booster K1 multi-robot soccer',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'team_bridge = booster_comm.team_bridge:main',
        ],
    },
)
