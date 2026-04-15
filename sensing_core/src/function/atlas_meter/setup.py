from setuptools import setup, find_packages
from glob import glob
from pathlib import Path

package_name = 'atlas_meter'
base_dir = Path(__file__).resolve().parent
ocr_assets = [str(p.relative_to(base_dir))
              for p in (base_dir / 'ocr' / 'assets').glob('*')
              if p.is_file()]
module_dirs = [
    'angle_reading_fit',
    'geometry',
    'hdr_enhance',
    'keypoint_detect',
    'meter_detect',
    'ocr',
    'pointer_seg',
]


def collect_data_files(sub_dir: str):
    target_dir = base_dir / sub_dir
    if not target_dir.exists():
        return []
    paths = []
    for file_path in target_dir.rglob('*'):
        if not file_path.is_file():
            continue
        if any(part in {'__pycache__', '.ipynb_checkpoints', 'output', 'output_1.jpg', 'test_images'}
               for part in file_path.parts):
            continue
        paths.append(str(file_path.relative_to(base_dir)))
    return paths

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'pipeline.py', 'acl_manager.py']),
        ('share/' + package_name + '/models_om', glob('models_om/*.om')),
        ('share/' + package_name + '/ocr', ['ocr/ppocr_keys_v1.txt']),
        ('share/' + package_name + '/ocr/assets', ocr_assets),
                *[(f'share/{package_name}/{sub_dir}', collect_data_files(sub_dir))
                    for sub_dir in module_dirs],
    ],
    install_requires=[
        'setuptools',
        'numpy>=1.21,<2.0',
    ],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='ROS2 node wrapping Atlas meter pipeline',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'atlas_meter_node = atlas_meter.ros_node:main',
        ],
    },
)
