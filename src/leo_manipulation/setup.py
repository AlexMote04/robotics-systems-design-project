from setuptools import find_packages, setup

package_name = 'leo_manipulation'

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
    maintainer='student',
    maintainer_email='student@todo.todo',
    description='myCobot 280 Pi manipulation control for the Leo Rover lab.',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'point_arm = leo_manipulation.point_arm:main',
            'arm_demo = leo_manipulation.arm_demo:main',
            'pick_place_demo = leo_manipulation.pick_place_demo:main',
            'arm_bridge = leo_manipulation.arm_bridge:main',
            'arm_control_gui = leo_manipulation.arm_control_gui:main',
        ],
    },
)
