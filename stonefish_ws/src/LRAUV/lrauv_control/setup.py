from setuptools import find_packages, setup

package_name = 'lrauv_control'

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
    maintainer='ale',
    maintainer_email='puglisialessandro27@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'odom2tf = lrauv_control.odom2tf:main',
            'lrauv_joy_teleop = lrauv_control.lrauv_joy_teleop:main',
            'lrauv_keyboard_teleop = lrauv_control.lrauv_keyboard_teleop:main',
        ],
    },
)
