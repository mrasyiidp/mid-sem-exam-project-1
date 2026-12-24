from setuptools import find_packages, setup

package_name = 'pj1_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pj1',
    maintainer_email='pj1@example.com',
    description='Kontrol autonomous PJ1',
    license='MIT',
    entry_points={
        'console_scripts': [
            'encoder_odometry = pj1_control.encoder_odometry:main',
            'vision_node = pj1_control.vision_node:main',
            'navigator = pj1_control.navigator:main',
        ],
    },
)
