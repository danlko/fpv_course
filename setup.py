from glob import glob

from setuptools import find_packages, setup

package_name = 'fpv_course'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/launch', glob('launch/*')),
        ('share/' + package_name + '/models', glob('models/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='danylo',
    maintainer_email='139391806+danlko@users.noreply.github.com',
    description='Автономний політ БПЛА за маршрутом з обходом перешкод',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'flight_test = fpv_course.flight_test.main:main',
            'mission = fpv_course.mission_node:main',
        ],
    },
)
