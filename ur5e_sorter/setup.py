from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ur5e_sorter'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),
        ('share/' + package_name + '/urdf', glob('urdf/*')),
        ('share/' + package_name + '/config', glob('config/*')),
    ],
    package_data={'': ['py.typed']},
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Petr Semiguk',
    maintainer_email='semiguksg@gmail.com',
    description='TODO: Package description',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
             'move_to_pose = ur5e_sorter.move_to_pose:main',
             'cube_detector = ur5e_sorter.cube_detector:main',
             'add_table = ur5e_sorter.add_table:main',
             'pick_cube = ur5e_sorter.pick_cube:main',
             'panel = ur5e_sorter.panel:main',
             'teach_poses = ur5e_sorter.teach_poses:main',
             'tour = ur5e_sorter.pick_cube:tour',
             'sort_all = ur5e_sorter.pick_cube:sort_all',
        ],
    },
)
