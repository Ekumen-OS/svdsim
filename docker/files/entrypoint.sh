#!/bin/bash

# Copyright 2025 Ekumen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

if [ $# -eq 0 ]; then
    echo "Missing command line argument"
    echo "Usage: $(basename $0) <command>"
    exit 1
fi

if [ -z "$ROS_DISTRO" ]; then
    echo "ROS_DISTRO is not set"
    exit 1
fi

# Keep build trees and caches separate per ROS distribution, so that switching
# distributions never reuses artifacts compiled against another one.
PERSISTENCE_DIR=$USER_WS/persistence/$(id -u)/$ROS_DISTRO

mkdir -p $PERSISTENCE_DIR/cache
mkdir -p $PERSISTENCE_DIR/ccache
mkdir -p $PERSISTENCE_DIR/install
mkdir -p $PERSISTENCE_DIR/build

rm -rf $HOME/.cache
rm -rf $HOME/.ccache

ln -s $PERSISTENCE_DIR/cache  $HOME/.cache
ln -s $PERSISTENCE_DIR/ccache  $HOME/.ccache
ln -s $PERSISTENCE_DIR/install $USER_WS/install
ln -s $PERSISTENCE_DIR/build   $USER_WS/build


# if bash_history is not a symlink or if it does not exist, remove it and create a new symlink
if [ ! -h "$HOME/.bash_history" ]; then
    if [ -f "$HOME/.bash_history" ]; then
        rm $HOME/.bash_history
    fi
    touch $USER_WS/persistence/$(id -u)/.bash_history
    ln -s $USER_WS/persistence/$(id -u)/.bash_history $HOME/.bash_history
fi

if [ ! -f "$PERSISTENCE_DIR/COLCON_IGNORE" ]; then
    touch $PERSISTENCE_DIR/COLCON_IGNORE
fi

. /opt/ros/$ROS_DISTRO/setup.bash

ros2 daemon start

echo
echo "ROS_DISTRO                    : $ROS_DISTRO"
echo "ROS_DOMAIN_ID                 : $ROS_DOMAIN_ID"
echo "ROS_AUTOMATIC_DISCOVERY_RANGE : $ROS_AUTOMATIC_DISCOVERY_RANGE"
echo

# set the flag indicating that fixuid is done
touch fixuid_complete

exec "$@"
