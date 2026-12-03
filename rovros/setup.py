import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'rovros'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rov',
    maintainer_email='rov@todo.todo',
    description='Node ROS 2 untuk ROV',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
    	    'att_node = rovros.rov_att:main',
	        'depth_node = rovros.rov_depth:main',
	        'control_node = rovros.rov_control:main',
	        'joyudp_node = rovros.rov_joyudp:main',
            'camera_node = rovros.rov_camera:main',
            'failsafe_node = rovros.rov_failsafe:main',
            'keyboard_node = rovros.rov_keyboardudp:main',
            'rolltrig_node = rovros.rov_rolltrig:main',
            'videosubmission_node = rovros.rov_videosubmission:main',
            'recordmov_node = rovros.rov_recordmov:main',
            'replaymov_node = rovros.rov_replaymov:main',
            #SAUVC 2027 (rovros/sauvc_2027)
            'sauvc_cam = rovros.sauvc_2027.sauvc_cam:main',
            'sauvc_qual = rovros.sauvc_2027.sauvc_qual:main'
        ],
    },
)
