from setuptools import find_packages, setup
from glob import glob

package_name = 'joystick_control'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py'))
    ],
    install_requires=['setuptools'],
    maintainer='Steven Gallego',
    maintainer_email='71862429+jhairssteven@users.noreply.github.com',
    description='Virtual joystick teleop served over WiFi to a browser.',
    license='TODO: License declaration',
    tests_require=['pytest'],
    package_data={'joystick_control': ['web/index.html']},
    zip_safe=False,
    entry_points={
        'console_scripts': [
            'virtual_joystick = joystick_control.virtual_joystick:main',
        ],
    },
)
