from glob import glob

from setuptools import find_packages, setup

package_name = 'caid_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # modelo YOLO (best.onnx o best.pt): perception_node lo busca en
        # package://caid_perception/models/best.pt
        ('share/' + package_name + '/models', glob('models/*.onnx') + glob('models/*.pt')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='catas14',
    maintainer_email='catalina.sbiglio@mi.unc.edu.ar',
    description='Percepción CAID 2026: cubos, flechas y depósitos con la ESP32-CAM',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'perception_node = caid_perception.perception_node:main',
            'hsv_tuner = caid_perception.tools.hsv_tuner:main',
            'calibrate_camera = caid_perception.tools.calibrate_camera:main',
        ],
    },
)
