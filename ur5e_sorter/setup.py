from setuptools import find_packages, setup

package_name = 'ur5e_sorter'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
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
        ],
    },
)
