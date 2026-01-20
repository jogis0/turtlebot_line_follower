# How to launch
## Updating OpenCR software
In some cases OpenCR may require you to update it's software. You can do this by following [the ROBOTIS manual](https://emanual.robotis.com/docs/en/platform/turtlebot3/opencr_setup/#opencr-setup).
These are the commands to update the software if you have it downloaded
```console
export OPENCR_MODEL=burger
export OPENCR_PORT=/dev/ttyACM0
cd ./opencr_update
./update.sh $OPENCR_PORT $OPENCR_MODEL.opencr
```

## Launching bringup
To launch the bringup node required for communicating with the OpenCR, run this command:
```console
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=none
ros2 launch turtlebot3_bringup robot.launch.py
```

## Launching nodes
To launch the nodes, run one of the following commands.
```console
ros2 run line_follower follower_PID

ros2 run line_follower follower_PID_backtrack

ros2 run line_follower follower_fuzzy

ros2 run line_follower follower_fuzzy_backtrack

ros2 run line_follower human_stats
```

## Building nodes
If you made some changes, you can build the files using the following command:
```console
colcon build --symlink-install
```