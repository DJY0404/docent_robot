import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'docent_robot'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        (os.path.join('share', package_name, 'models', 'docent'), glob('models/docent/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'data'), glob('data/*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*.yaml') + glob('maps/*.pgm')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maintainer',
    maintainer_email='djy404079@gmail.com',
    description='Custom docent robot and museum world (Gazebo simulation).',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'tour_node = docent_robot.tour_node:main',
        'call_node = docent_robot.call_node:main'
    ]},
)
