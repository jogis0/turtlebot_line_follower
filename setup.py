from setuptools import find_packages, setup

package_name = 'line_follower'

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
    maintainer='turtlebot3',
    maintainer_email='turtlebot3@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "follower_PID = line_follower.follower_PID:main",
            "follower_PID_backtrack = line_follower.follower_PID_backtrack:main",
            "follower_fuzzy = line_follower.follower_fuzzy:main",
            "follower_fuzzy_backtrack = line_follower.follower_fuzzy_backtrack:main",
            "human_stats = line_follower.human_statistics:main"
        ],
    },
)
