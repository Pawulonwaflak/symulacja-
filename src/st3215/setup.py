from setuptools import find_packages, setup

package_name = 'st3215'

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
    maintainer='kuba-pawlak',
    maintainer_email='pawlakkuba272@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        'dane_node = st3215.dane_serwo:main',
        'test_command = st3215.test_command:main',
        ],
    },
)
