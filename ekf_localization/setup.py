"""Install the NumPy library and ROS 2 entry point."""

from setuptools import setup

name = 'ekf_localization'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/launch', ['launch/localization.launch.py']),
        ('share/' + name + '/config', ['config/ekf.yaml']),
    ],
    python_requires='>=3.10',
    install_requires=['numpy', 'setuptools'],
    tests_require=['pytest'],
    license='MIT',
    zip_safe=False,
    entry_points={'console_scripts': ['estimator = ekf_localization.estimator_node:main']},
)
