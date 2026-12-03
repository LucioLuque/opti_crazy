from glob import glob

from setuptools import find_packages, setup

package_name = 'mision_aro'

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
            'fake_mocap = mision_aro.fake_mocap:main',
            'mission_manager = mision_aro.mission_manager:main',
            'safety = mision_aro.safety:main',
            'viz = mision_aro.viz:main',
            'sim_server = mision_aro.sim_server:main',
            'validar_requisitos = mision_aro.validar:main',
            'chequeo = mision_aro.chequeo:main',
            'escenario = mision_aro.escenario:main',
            'radio = mision_aro.radio:main',
            'poses_bridge = mision_aro.poses_bridge:main',
        ],
    },
)
