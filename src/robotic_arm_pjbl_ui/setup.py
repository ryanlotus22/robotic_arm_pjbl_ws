import os

from setuptools import find_packages, setup

package_name = 'robotic_arm_pjbl_ui'


def web_files():
    """Semua file di folder web/ dipasang ke share/<paket>/web/ (struktur folder tetap)."""
    groups = {}
    for root, _, files in os.walk('web'):
        for name in sorted(files):
            target = os.path.join('share', package_name, root)
            groups.setdefault(target, []).append(os.path.join(root, name))
    return sorted(groups.items())


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + web_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Panel operator berbasis web Robotic Arm PjBL (digital twin, FK/IK, sequence)',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'panel_operator = robotic_arm_pjbl_ui.main:main',
        ],
    },
)
