from glob import glob
from setuptools import setup

setup(
    name='path_sequencer', version='0.1.0', packages=['path_sequencer'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/path_sequencer']),
        ('share/path_sequencer', ['package.xml']),
        ('share/path_sequencer/config', glob('config/*.yaml')),
        ('share/path_sequencer/launch', glob('launch/*.py')),
        ('share/path_sequencer/doc', glob('doc/*.md')),
    ],
    install_requires=['setuptools'],
    maintainer='user', maintainer_email='user@example.com',
    description='Sequential execution of YAML path targets', license='Apache-2.0',
    entry_points={'console_scripts': ['path_sequencer = path_sequencer.node:main']},
)
