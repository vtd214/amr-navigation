# source after install/setup.bash: use CycloneDDS on ROS_DOMAIN_ID 30. PC and Pi must both use it.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/tiv_ws/cyclonedds/cyclonedds.xml ROS_DOMAIN_ID=30
