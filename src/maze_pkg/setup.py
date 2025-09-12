from setuptools import find_packages, setup
from glob import glob

package_name = 'maze_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/maze_world_with_tb3.launch.py', 
            'launch/maze_world.launch.py', 
            'launch/nav2.launch.py',
            'launch/spawn_tb3.launch.py',
            'launch/nav2_tb3_simulation.launch.py',
            'launch/multi_nav2_tb3_simulation.launch.py',
            'launch/multi_explorer.launch.py',
            'launch/multi_metrics.launch.py'
            ]),
        (f'share/{package_name}/config', glob('config/*.yaml')),
        (f'share/{package_name}/config', glob('config/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='enes',
    maintainer_email='enes@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            "wall_fallower = maze_pkg.wall_fallower:main",
            "cartographer = maze_pkg.cartographer:main",
            "nav_pose_goal = maze_pkg.nav_pose_goal:main",
            "nav_pose_initial = maze_pkg.nav_pose_initial_pub:main",
            "nav_pose_path_compute = maze_pkg.nav_pose_path_compute:main",
            "metric_calculator = maze_pkg.metric_calculator:main",
            "explorer = maze_pkg.explorer:main",
            "twist_bridge_cmd_vel_stamped = maze_pkg.twist_bridge_cmd_vel_stamped:main",
            "multi_explorer = maze_pkg.multi_explorer:main",
            ]
    },
)
