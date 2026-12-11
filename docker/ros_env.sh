# In jedem Terminal des ROS-Containers sourcen: Daten von Isaac per UDP statt Shared Memory.
unset FASTDDS_BUILTIN_TRANSPORTS
export ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT
export FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/tiago_pro_ws/src/tiago_pro_isaac/docker/fastdds_udp.xml
source $HOME/tiago_pro_ws/install/setup.bash
