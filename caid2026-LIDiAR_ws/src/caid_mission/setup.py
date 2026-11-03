from setuptools import find_packages, setup

package_name = 'caid_mission'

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
    description='CAID 2026: misión (máquina de estados de la prueba completa)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mission_node = caid_mission.mission_node:main',
            'fake_arm = caid_mission.fake_arm:main',
            'sim_judge = caid_mission.sim_judge:main',
            'sim_clock = caid_mission.sim_clock:main',
            'sim_summary = caid_mission.sim_summary:main',
        ],
    },
)
