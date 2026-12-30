from glob import glob

from setuptools import find_packages, setup

package_name = 'vdp_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/test_worlds', glob('test_worlds/*.sdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='suhyuk',
    maintainer_email='suhyuk@todo.todo',
    description='컵과 사람을 찾아 3D 위치와 속도를 추적한다',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'detector_node = vdp_perception.detector_node:main',
            'tracker_node = vdp_perception.tracker_node:main',
        ],
    },
)
