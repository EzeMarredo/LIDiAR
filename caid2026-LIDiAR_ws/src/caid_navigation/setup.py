from glob import glob

from setuptools import find_packages, setup

package_name = 'caid_navigation'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/worlds', glob('worlds/*.world')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='catas14',
    maintainer_email='catalina.sbiglio@mi.unc.edu.ar',
    description='Navegación CAID 2026: capa reactiva + mapa topológico y decisión',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'navigation_node = caid_navigation.navigation_node:main',
            'nav_decision_node = caid_navigation.nav_decision_node:main',
            'fake_maze = caid_navigation.fake_maze:main',
            'maze_audit = caid_navigation.maze_world:main',
            'sim_robot = caid_navigation.sim_robot:main',
            'medir_encoders = caid_navigation.medir_encoders:main',
        ],
    },
)
