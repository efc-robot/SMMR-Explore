#!/bin/bash
set -e
source /opt/carto_ros/setup.bash
source /catkin_ws/devel/setup.bash
exec "$@"
