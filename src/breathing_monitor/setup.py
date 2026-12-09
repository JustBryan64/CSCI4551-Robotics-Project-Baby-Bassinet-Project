from setuptools import find_packages, setup

package_name = 'breathing_monitor'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/breathing_launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aoziz',
    maintainer_email='aoziz@gmail.com',
    description='Radar breathing monitor',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'radar_sim = breathing_monitor.radar_sim_node:main',
            'breathing_estimator = breathing_monitor.breathing_estimator_node:main',
            'alert_stub = breathing_monitor.alert_stub_node:main',
            'face_detection = breathing_monitor.face_detection_node:main',
            'bassinet_decision = breathing_monitor.bassinet_decision_node:main',
        ],
    },
)
