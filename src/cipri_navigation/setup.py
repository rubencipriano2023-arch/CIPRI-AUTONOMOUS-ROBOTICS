from setuptools import find_packages, setup

package_name = 'cipri_navigation'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ruben',
    maintainer_email='rubencipriano2023-arch@users.noreply.github.com',
    description='Planeamento A*, exploração por fronteiras, visão OpenCV e missões para o robô CIPRI.',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'astar_planner = cipri_navigation.astar_planner_node:main',
            'vision_node = cipri_navigation.vision_node:main',
            'mission_node = cipri_navigation.mission_node:main',
            'frontier_explorer = cipri_navigation.frontier_explorer_node:main',
        ],
    },
)
