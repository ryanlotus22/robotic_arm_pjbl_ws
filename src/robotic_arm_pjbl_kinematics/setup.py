from setuptools import find_packages, setup

package_name = 'robotic_arm_pjbl_kinematics'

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
    description='Forward dan inverse kinematics Robotic Arm PjBL',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'fk = robotic_arm_pjbl_kinematics.cli:fk_main',
            'ik = robotic_arm_pjbl_kinematics.cli:ik_main',
        ],
    },
)
