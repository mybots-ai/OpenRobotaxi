"""The Fast DDS profile shared by the bag player and the live publisher. No dependencies: the live publisher imports
it in a plain ROS 2 install, where the bag writer's mcap packages are not present."""

# Fast DDS profile for the PLAYER (`FASTRTPS_DEFAULT_PROFILES_FILE=<file> ros2 bag play ...`): writer heartbeat 50 ms instead
# of Fast DDS's default 3 s, so a message whose first transmission was lost is re-sent within 50 ms, not up to 3 s later.
FASTDDS_PLAYER_XML = """<?xml version="1.0" encoding="UTF-8"?>
<!-- Fast DDS profile for "ros2 bag play" (Fast DDS is the default middleware of ROS 2 Jazzy).
     Use: set the environment variable FASTRTPS_DEFAULT_PROFILES_FILE to <this file> for the PLAYER process only;
     the full command is in docs/ROS2_ADAPTER.md (Quickstart) and is printed by "mybots-ros2 export".
     It shortens the writer heartbeat from Fast DDS's default 3 s to 50 ms, so a message whose first transmission
     was lost is re-sent within 50 ms instead of up to 3 s later. Without it a reliable subscriber still gets every
     message, but in bursts up to 3 s late. -->
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <data_writer profile_name="mybots_player_writer" is_default_profile="true">
    <times><heartbeatPeriod><sec>0</sec><nanosec>50000000</nanosec></heartbeatPeriod></times>
  </data_writer>
</profiles>
"""
