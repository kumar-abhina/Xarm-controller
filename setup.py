from setuptools import setup, find_packages
import os

# Read README for long description
here = os.path.abspath(os.path.dirname(__file__))
try:
    with open(os.path.join(here, 'README.md'), encoding='utf-8') as f:
        long_description = f.read()
except FileNotFoundError:
    long_description = ''

setup(
    name='xarm-control',
    version='0.1.0',
    author='Alex',
    author_email='alex@example.com',
    description='xArm control package with IK, trajectory generation, and sim twin support',
    long_description=long_description,
    long_description_content_type='text/markdown',
    url='https://github.com/yourusername/xarm-control',
    
    packages=find_packages(),
    package_data={
        'xarm_controller': ['../urdf/*.urdf', '../urdf/meshes/*'],
    },
    include_package_data=True,
    
    python_requires='>=3.8',
    
    install_requires=[
        'numpy',
        'pin',
        'pyserial',
    ],
    
    extras_require={
        'viz': ['meshcat'],
        'usb': ['hidapi'],
        'all': ['meshcat', 'hidapi'],
    },
    
    classifiers=[
        'Development Status :: 3 - Alpha',
        'Intended Audience :: Developers',
        'Intended Audience :: Science/Research',
        'License :: OSI Approved :: MIT License',
        'Programming Language :: Python :: 3',
        'Programming Language :: Python :: 3.8',
        'Programming Language :: Python :: 3.9',
        'Programming Language :: Python :: 3.10',
        'Programming Language :: Python :: 3.11',
        'Topic :: Scientific/Engineering :: Robotics',
    ],
    
    keywords='robotics, xarm, inverse-kinematics, pinocchio, robot-control',
)
