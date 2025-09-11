from setuptools import find_packages, setup

package_name = 'skybot_04_morphing_codes'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools','control'],
    zip_safe=True,
    maintainer='flow',
    maintainer_email='prasadujjwal2@gmail.com',
    description='Nodes for COG and J calculation for Skybot_04 morphing project',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'COG_and_J_node = skybot_04_morphing_codes.cog_and_J:main',
            'Thrust_controller = skybot_04_morphing_codes.thrust_controller:main',
            'High_level_controller = skybot_04_morphing_codes.accel_controller:main',
            'LQR_torque_controller = skybot_04_morphing_codes.LQR:main',
            'PID_rate_controller = skybot_04_morphing_codes.rate_pid_controller:main',
            'Control_allocator = skybot_04_morphing_codes.control_allocation:main',
            'Manual_controller = skybot_04_morphing_codes.manual_control:main'
        ],
    },
)
