from setuptools import setup, find_packages
from glob import glob
from pathlib import Path

package_name = 'atlas_abnormal_detect_photo'
base_dir = Path(__file__).resolve().parent
helper_files = [
    'detector.py',
    'preprocessing.py',
    'postprocessing.py'
]
helper_files = [str(p) for p in helper_files if (base_dir / p).exists()]
asset_files = [str(p.relative_to(base_dir))
               for p in (base_dir / 'assets').glob('*')
               if p.is_file()]

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name,
         ['package.xml', 'main.py', 'abnormal_detect.om', 'fusion_result.json', *helper_files]),
        ('share/' + package_name + '/assets', asset_files),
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
