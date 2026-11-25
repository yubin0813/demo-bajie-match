from setuptools import find_packages, setup

package_name = 'question1_project'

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
    maintainer='yubin0813',
    maintainer_email='lyb1437585448@qq.com',
    description='八界杯初赛题一：关节分步驱动与 RViz 展示',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'q1 = question1_project.q1:main',
        ],
    },
)
