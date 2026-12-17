import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'petdog_walk'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Jishnu Guttula',
    maintainer_email='243481989+jishnuguttula@users.noreply.github.com',
    description='Launches the PET_DOG servo driver together with a gait script.',
    license='Apache-2.0',
    entry_points={'console_scripts': []},
)
