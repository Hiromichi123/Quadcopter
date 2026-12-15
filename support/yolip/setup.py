from setuptools import find_packages, setup

package_name = 'yolip'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(),
    package_data={package_name: ["list_cn.yaml"]},
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=[
        'setuptools',
        'torch',
        'torchvision',
        'ultralytics',
        'opencv-python<4.12',
        'pyyaml',
        'matplotlib',
        'tqdm',
        'numpy<2',
        'cn-clip',
    ],
    zip_safe=True,
    maintainer='Hiromichi123',
    maintainer_email='2271612727@qq.com',
    description='clip + yolo包',
    license='Apache License 2.0',
    entry_points={
        'console_scripts': [
            'yolip = yolip.scripts.main:main',
            'scene_analyzer = yolip.scripts.scene_node:main',
            'visual_plan = yolip.scripts.visual_plan:main',
        ],
    },
)
