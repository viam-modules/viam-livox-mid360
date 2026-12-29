#!/usr/bin/env bash
# meta.json "build.setup": runs on Viam's cloud build machine before the build.
# The lidar-inertial odometry estimator (lio/native) needs the Eigen headers.
set -euo pipefail

if [ ! -f /usr/include/eigen3/Eigen/Core ]; then
    sudo=""
    if [ "$(id -u)" != "0" ]; then
        sudo="sudo"
    fi
    export DEBIAN_FRONTEND=noninteractive
    $sudo apt-get update -qq
    $sudo apt-get install -qy libeigen3-dev
fi

make sdk
