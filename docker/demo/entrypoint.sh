#!/bin/bash
set -e
source /opt/ros/melodic/setup.bash
source /ws/devel/setup.bash
exec "$@"
