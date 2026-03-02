import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'sj_launch'


def _files(pattern: str):
    return [path for path in glob(pattern) if os.path.isfile(path)]


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), _files('launch/*')),
        (os.path.join('share', package_name, 'config'), _files('config/*')),
        (os.path.join('share', package_name, 'rviz'), _files('rviz/*')),
        (os.path.join('share', package_name, 'plot_juggler'), _files('plot_juggler/*')),
        (os.path.join('share', package_name, 'urdf'), _files('urdf/*'))
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='root',
    maintainer_email='root@todo.todo',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
