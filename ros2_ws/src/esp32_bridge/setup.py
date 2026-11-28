from setuptools import find_packages, setup

package_name = 'esp32_bridge'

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
    maintainer='Manuel Salazar',
    maintainer_email='71711781+ManuelL4L5@users.noreply.github.com',
    description='ROS 2 <-> ESP32-S3 serial bridge for the 4-DOF arm, plus kinematics and trajectories (fkine/)',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'esp32_bridge_node = esp32_bridge.esp32_bridge_node:main',
            # the scripts in fkine/ are run directly: cd fkine && python3 trayectory.py
        ],
    },
)
