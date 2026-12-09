import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'yolo_camara'

model_files = []
for model_dir in glob('models/*'):
    if os.path.isdir(model_dir):
        files = [f for f in glob(os.path.join(model_dir, '*')) if os.path.isfile(f)]
        if files:
            model_files.append((os.path.join('share', package_name, model_dir), files))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + model_files,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vm-jsc',
    maintainer_email='vm-jsc@todo.todo',
    description='Nodo de deteccion y segmentacion con YOLO y NCNN para ROS 2',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detectar = yolo_camara.nodo_yolo:main',
        ],
    },
)
