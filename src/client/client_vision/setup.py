from setuptools import find_packages, setup

package_name = 'client_vision'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/model', ['model/best.pt']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Changseok Hyun',
    maintainer_email='hyuncs363@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vision_subscriber = client_vision.detection.detection:main',
            'detection_refiner = client_vision.detection_refiner.detection_refiner.detection_refiner:main',
        ],
    },
)
