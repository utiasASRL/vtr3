from setuptools import find_packages, setup

package_name = 'vtr_standalone_controllers'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Explicitly install all launch files
        ('share/' + package_name + '/launch', [
            'launch/standalone_controller.launch.py',
            'launch/standalone_controller.tmuxp.yaml',
        ]),
        # Explicitly install all default config files
        ('share/' + package_name + '/config', [
            'config/base_controller.yaml',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='asrl',
    maintainer_email='l.antonyshyn@hotmail.com',
    description='Standalone (non-VTR-plugin) ROS 2 controller nodes',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'standalone_controller = vtr_standalone_controllers.standalone_controller_node:main',
        ],
    },
)
