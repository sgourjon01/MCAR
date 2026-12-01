from setuptools import find_packages, setup

package_name = 'my_package_main'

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
    maintainer='insa',
    maintainer_email='insa@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'my_node_manager = my_package_main.my_node_manager:main',
            'my_node_robot = my_package_main.my_node_robot:main',
            'my_node_camera = my_package_main.my_node_camera:main'
        ],
    },
)
