from glob import glob

from setuptools import find_packages, setup

package_name = 'hoop_mission'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='luqo',
    maintainer_email='lluquematerazzi@udesa.edu.ar',
    description='Misión de 1 a 3 Crazyflies que pasan por un aro, en formación',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fake_mocap = hoop_mission.fake_mocap:main',
            'mission_manager = hoop_mission.mission_manager:main',
            'safety = hoop_mission.safety:main',
            'viz = hoop_mission.viz:main',
            'sim_server = hoop_mission.sim_server:main',
            'validate_requirements = hoop_mission.validate:main',
            'preflight = hoop_mission.preflight:main',
            'virtual_scene = hoop_mission.virtual_scene:main',
            'radio = hoop_mission.radio:main',
        ],
    },
)
