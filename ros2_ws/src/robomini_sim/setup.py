from setuptools import setup
from glob import glob
import os

package_name = 'robomini_sim'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*')),
        (os.path.join('share', package_name, 'urdf'),
         glob('urdf/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robomini',
    maintainer_email='robomini@example.com',
    description='ROBOMINI 2027 视觉算法节点',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'rune_referee = robomini_sim.rune_referee:main',
            'launcher_node = robomini_sim.launcher_node:main',
            'vision_node = robomini_sim.vision_node:main',
        ],
    },
)
