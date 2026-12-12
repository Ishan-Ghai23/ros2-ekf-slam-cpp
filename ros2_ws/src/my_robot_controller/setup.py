from setuptools import find_packages, setup

package_name = 'my_robot_controller'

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
    maintainer='administrator',
    maintainer_email='administrator@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'controller = my_robot_controller.controller:main',
            'lidar1 = my_robot_controller.lidar1:main',
            'control2 = my_robot_controller.control2:main',
            'camera = my_robot_controller.camera:main',
            'camera2 = my_robot_controller.camera2:main',
            'control3 = my_robot_controller.control3:main',
            'camera3 = my_robot_controller.camera3:main',
            'camera4 = my_robot_controller.camera4:main',
            'camera5 = my_robot_controller.camera5:main',
            'stero1 = my_robot_controller.stero1:main'

        ],
    },
)
