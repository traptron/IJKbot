from setuptools import find_packages, setup

package_name = 'vision'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/qr_reader.launch.py', 'launch/rpi_qr.launch.py',
            'launch/zxing_qr.launch.py', 'launch/victim_yolo.launch.py',
            'launch/aruco_reader.launch.py']),
        ('share/' + package_name + '/config', [
            'config/qr_reader.yaml', 'config/zxing_qr.yaml', 'config/victim_yolo.yaml',
            'config/all_elements_yolo.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='IJKbot Team',
    maintainer_email='team@ijkbot.local',
    description='Computer-vision nodes for IJKbot.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'qr_reader_node = vision.qr_reader_node:main',
            'zxing_qr_reader_node = vision.zxing_qr_node:main',
            'victim_yolo_node = vision.victim_yolo_node:main',
            'navigation_camera = vision.navigation_camera:main',
            'aruco_reader_node = vision.aruco_reader_node:main',
            'ice_detector_node = vision.ice_detector_node:main',
            'rpi_camera_node = vision.rpi_camera_node:main',
            'city_sign_node = vision.city_sign_node:main',
        ],
    },
)
