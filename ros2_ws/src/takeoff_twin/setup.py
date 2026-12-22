from glob import glob

from setuptools import find_packages, setup

package_name = 'takeoff_twin'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/urdf', glob('urdf/*.xacro')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
        ('share/' + package_name + '/meshes', glob('meshes/*.stl')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Viet Nguyen',
    maintainer_email='vietnguyen-77@users.noreply.github.com',
    description='ROS 2 link and live digital twin for the Takeoff rover',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'web_bridge = takeoff_twin.web_bridge:main',
            'fake_rover = takeoff_twin.fake_rover:main',
            'twin_bridge = takeoff_twin.twin_bridge:main',
            'tuner = takeoff_twin.tuner:main',
        ],
    },
)