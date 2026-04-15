from setuptools import setup, find_packages

package_name = 'sensing_data_manager'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='Shared data/session management utilities for sensing stack',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={},
)
