import os
from glob import glob

from setuptools import setup

package_name = 'f1tenth_sym'
share = os.path.join('share', package_name)

# Install web/ recursively so a built GUI (index.html, assets/...) can be dropped in.
web_files = [(os.path.join(share, root), [os.path.join(root, f) for f in files])
             for root, _, files in os.walk('web') if files]

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.engine'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (os.path.join(share, 'launch'), glob('launch/*.launch.py')),
        (os.path.join(share, 'config'), glob('config/*.yaml')),
        (os.path.join(share, 'maps'), glob('maps/*')),
        *web_files,
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='f1tenth_sym maintainers',
    maintainer_email='maintainer@example.com',
    description='F1TENTH simulator for ROS 2 with a WebSocket/HTTP interface for a browser GUI',
    license='MIT',
    entry_points={'console_scripts': [
        'sim = f1tenth_sym.sim_node:main',
        'watch = f1tenth_sym.watch_node:main',
    ]},
)
