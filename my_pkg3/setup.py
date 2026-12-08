from setuptools import find_packages, setup

package_name = 'my_pkg3'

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
    maintainer='zeinamohamedkassem',
    maintainer_email='zeinakassem200@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
           'encoder_imu_tracker3 = my_pkg3.encoder_imu_tracker3:main',
        'mapping3= my_pkg3.mapping3:main',
        ],
    },
)