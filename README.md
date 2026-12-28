# AIT Pune Virtual Campus for Gazebo Jetty (ROS 2 Lyrical)

**Status:** converted and statically checked. NOT yet launched in Gazebo (see validation_report.md).

## Run (WSL2)
    mkdir -p ~/AIT_Cesium_DigitalTwin && cd ~/AIT_Cesium_DigitalTwin
    unzip /path/to/AIT_Gazebo_SDF.zip && cd AIT_Gazebo_SDF
    ./validate.sh            # parse check + 60 s headless run -> validation_runtime.log
    ./launch.sh              # with GUI
    ./launch.sh --software   # fallback if the GPU/OGRE2 path fails (slow)

## Regenerate the meshes
    python3 scripts/convert_glb.py /path/to/AIT_Virtual_Campus.glb      # needs numpy, pillow
Options: `--kerb-collision` (make road kerbs solid), `--keep-proxies` (restore the white boxes).

## Robotics
- World frame is Z-up, metres. Spawn poses: spawn_points.yaml. Example:

      ros2 run ros_gz_sim create -world ait_campus -file robot.sdf -x 0 -y -135 -z 0.2 -Y 1.5708

- Loaded systems: physics, user commands, scene broadcaster, sensors (GPU LiDAR, depth), IMU, contact.
  Odometry comes from the robot's own drive plugin. Bridge topics with ros_gz_bridge.
- maps/ait_campus.yaml is a 0.25 m/px Nav2 map (slice 0.1-1.5 m). It is for a map frame equal to the world frame.
  Building interiors show as free cells although walls enclose them.
- GPU LiDAR and depth cameras see the VISUAL mesh, so they also see kerbs and canopies that have no collision.
  A LiDAR mounted below 0.23 m will disagree with the map at kerbs.
- No explicit navigation path file is included; plan on the map.
