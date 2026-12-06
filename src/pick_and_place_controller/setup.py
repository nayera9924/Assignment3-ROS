from setuptools import find_packages, setup

package_name = 'pick_and_place_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='maria-magdy',
    maintainer_email='mariamagdy.f@gmail.com',
    description='Pick and Place Controller',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pick_and_place_server = pick_and_place_controller.pick_and_place_server:main',
        ],
    },
)
