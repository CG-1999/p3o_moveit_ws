from setuptools import find_packages, setup

package_name = 'command_station'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='chandan_gupta',
    maintainer_email='chandan_gupta@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'command_station = command_station.command_station:main',
            'voice_recognizer = command_station.voice_recognizer:main',
            'command_dispatcher = command_station.command_dispatcher:main',
        ],
    },
)
