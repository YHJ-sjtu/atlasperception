from setuptools import setup, find_packages

package_name = 'atlas_abnormal_detect_photo'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'numpy>=1.21,<2.0',
    ],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='ROS2 node wrapping Atlas abnormal detection pipeline',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'abnormal_detect_node = atlas_abnormal_detect_photo.ros_node:main',
        ],
    },
)
