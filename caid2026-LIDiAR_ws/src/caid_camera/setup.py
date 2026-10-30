from glob import glob

from setuptools import find_packages, setup

package_name = 'caid_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='catas14',
    maintainer_email='catalina.sbiglio@mi.unc.edu.ar',
    description='Stream MJPEG de la ESP32-CAM a topics de imagen de ROS 2',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_node = caid_camera.camera_node:main',
            'fake_esp32cam = caid_camera.fake_esp32cam:main',
        ],
    },
)
