from setuptools import find_packages, setup

package_name = 'robotic_arm_pjbl_control'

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
    maintainer='user',
    maintainer_email='user@example.com',
    description='Pengirim trajectory dan teleop (slider/keyboard) Robotic Arm PjBL',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'send_trajectory = robotic_arm_pjbl_control.send_trajectory:main',
            'teleop_keyboard = robotic_arm_pjbl_control.teleop_keyboard:main',
            'teleop_slider = robotic_arm_pjbl_control.teleop_slider:main',
            'uji_esp32 = robotic_arm_pjbl_control.uji_esp32:main',
        ],
    },
)
