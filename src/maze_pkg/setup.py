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
        ('share/' + package_name + '/launch', ['launch/tb3_maze_world.launch.py', 'launch/maze_world.launch.py']),
        (f'share/{package_name}/config', glob('config/*.yaml'))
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
            "wall_fallower1 = maze_pkg.wall_fallow1:main",
            "wall_fallower2 = maze_pkg.wall_fallow2:main",
            "cartographer = maze_pkg.cartographer:main",
            "nav_pose_goal = maze_pkg.nav_pose_goal:main",
            "nav_pose_initial = maze_pkg.nav_pose_initial_pub:main",
            "nav_pose_path_compute = maze_pkg.nav_pose_path_compute:main",
            "frontier_listener = maze_pkg.map_listener:main",
            "clock_listener = maze_pkg.clock_listener:main",
            "distance_calculator = maze_pkg.distance_calculator:main",
            "explored_map_listener = maze_pkg.explored_map_listener:main",
            "metric_calculator = maze_pkg.metric_calculator:main"
            ]
    },
)
