from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join("share", package_name, "launch"), glob("launch/launcher.py")),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@mail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "odomEnc = odomEnc.odomEnc:main",
            "radioPose = radioPose.radioPose:main",
            "laserMap = laserMap.laserMap:main",
        ],
    },
)