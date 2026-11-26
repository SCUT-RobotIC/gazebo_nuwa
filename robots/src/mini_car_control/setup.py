from setuptools import find_packages, setup

package_name = 'mini_car_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config',
            ['config/tower_spots.yaml', 'config/tower_check_wlr716.yaml']),
        ('share/' + package_name + '/launch',
            ['launch/tower_check_wlr716.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wyq',
    maintainer_email='wyq@todo.todo',
    description='Swerve control, Pure Pursuit tracking and GLIM integration',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'localization_monitor = mini_car_control.localization_monitor:main',
            'field_view = mini_car_control.field_view:main',
            'pure_pursuit = mini_car_control.pure_pursuit:main',
            'publish_path = mini_car_control.publish_path:main',
            'swerve_controller = mini_car_control.swerve_controller:main',
            'teleop_wasd = mini_car_control.teleop_wasd:main',
            'tower_check = mini_car_control.tower_check:main',
            'odom_to_tf = mini_car_control.odom_to_tf:main',
            'br_mission = mini_car_control.br_mission:main',
            'place_block = mini_car_control.place_block:main',
            'add_point_time = mini_car_control.add_point_time:main',
            'goto_pose = mini_car_control.goto_pose:main',
        ],
    },
)
