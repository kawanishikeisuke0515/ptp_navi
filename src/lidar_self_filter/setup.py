from glob import glob
from setuptools import find_packages, setup

package_name = 'lidar_self_filter'
setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/docs', glob('docs/*.md')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nomad',
    maintainer_email='nomad@todo.todo',
    description='Remove robot body returns from LaserScan messages.',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={'console_scripts': [
        'lidar_self_filter = lidar_self_filter.lidar_self_filter:main',
    ]},
)
