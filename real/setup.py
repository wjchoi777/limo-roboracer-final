from glob import glob

from setuptools import setup

package_name = 'limo_race'

setup(
    name=package_name,
    version='3.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wjchoi777',
    maintainer_email='wonjun0206@gmail.com',
    description='LIMO PRO roboracer exam launch files',
    license='MIT',
    entry_points={},
)
