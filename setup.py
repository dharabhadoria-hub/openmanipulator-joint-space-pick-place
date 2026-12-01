from setuptools import find_packages, setup

package_name = 'module2_pick_and_place'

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
    maintainer='dhara',
    maintainer_email='dhara.bhadoria@iitgn.ac.in',
    description='Joint-space pick-and-place for OpenManipulator-X',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'manipulator = module2_pick_and_place.manipulator:main',
            'sin = module2_pick_and_place.sin:main',
            'pp_launch = module2_pick_and_place.pp_launch:main',
            'd_pp = module2_pick_and_place.d_pp:main',
            'sn_pp = module2_pick_and_place.sn_pp:main',
            'db_pp = module2_pick_and_place.db_pp:main',
        ],
    },
)
