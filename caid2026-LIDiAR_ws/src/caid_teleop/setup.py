from setuptools import find_packages, setup

package_name = 'caid_teleop'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='catas14',
    maintainer_email='catalina.sbiglio@mi.unc.edu.ar',
    description='Panel de teleoperación del Armadillo (motores, brazo, video, telemetría)',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'teleop_gui = caid_teleop.teleop_gui:main',
            'nav_monitor = caid_teleop.nav_monitor:main',
        ],
    },
)
