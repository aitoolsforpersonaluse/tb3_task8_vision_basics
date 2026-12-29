from setuptools import setup

name = 'tb3_task8_vision_basics'
setup(
    name=name,
    version='0.0.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    entry_points={'console_scripts': [
        f'{n} = {name}.{n}:main'
        for n in ('make_targets', 'capture', 'calibrate', 'detect', 'correct')
    ]},
)
