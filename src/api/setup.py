from setuptools import setup, find_packages

package_name = 'api_bridge'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'fastapi', 'uvicorn'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='REST API bridge for sensing ROS2 stack',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'api_bridge_node = api_bridge.bridge_node:main',
        ],
    },
)
