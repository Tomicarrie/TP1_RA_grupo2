from setuptools import find_packages, setup

package_name = 'tp1_ra'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='delfina',
    maintainer_email='dchavezblasi@udesa.edu.ar',
    description='TP1 Robotica Avanzada - Localizacion y Mapeo',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'odom_node = tp1_ra.odom_node:main',
            'mapping_node = tp1_ra.mapping_node:main',
            'nav_node = tp1_ra.nav_node:main',
        ],
    },
)
