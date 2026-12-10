from setuptools import setup
from glob import glob

package_name = 'object_detection'

setup(
    name=package_name,
    version='0.1.0',

    py_modules=[
        'pink_detector',
        'gaussian_color',
        'calibrate_pink',
    ],

    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            'share/' + package_name + '/config',
            glob('config/*.yaml')
        ),
    ],

    install_requires=['setuptools'],
    zip_safe=False,

    description='Gaussian Bayesian hot pink object detection',

    entry_points={
        'console_scripts': [
            'pink_detector = pink_detector:main',
            'calibrate_pink = calibrate_pink:main',
        ],
    },
)
