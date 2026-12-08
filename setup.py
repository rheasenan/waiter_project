from setuptools import find_packages, setup
from glob import glob

package_name = 'waiter_project'

# Create a mapping of other files to be copied in the src -> install
# build.  This is a list of tuples.  The first entry in the tuple is
# the install folder into which to place things.  The second entry is
# a list of files to place into that folder.
otherfiles = [
    ('share/' + package_name + '/launch', glob('launch/*')),
    ('share/' + package_name + '/urdf',   glob('urdf/*')),
]


setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ]+otherfiles,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robot',
    maintainer_email='robot@todo.todo',
    description='133a Project: waiter carrying a tray',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waiter = waiter_project.waiter_node:main',
            'trip   = waiter_project.waiter_trip:main',
            'target = waiter_project.waiter_target:main',
            'shelf = waiter_project.waiter_shelf:main',
            'obstacle = waiter_project.waiter_obstacle:main',
            'auto = waiter_project.waiter_auto:main',
        ],
    },
)
