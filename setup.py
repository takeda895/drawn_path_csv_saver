from setuptools import find_packages, setup

package_name = 'drawn_path_csv_saver'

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
    maintainer='takeda-r4',
    maintainer_email='takeda.ryuya.c7@s.gifu-u.ac.jp',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'path_csv_saver = drawn_path_csv_saver.path_csv_saver:main',
            'send_drawn_path_client = drawn_path_csv_saver.send_drawn_path_client:main'
        ],
    },
)
