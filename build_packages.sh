#!/bin/bash

set -e

workspace_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$workspace_dir"

# Source ROS 2 if this shell doesn't already have it (e.g. `docker exec` into a
# container bypasses the image's ENTRYPOINT, so ROS_DISTRO/AMENT_PREFIX_PATH
# etc. are never set - source it ourselves instead of failing deep inside CMake).
ros_distro="${ROS_DISTRO:-jazzy}"
if [ -z "$AMENT_PREFIX_PATH" ]; then
	ros_setup="/opt/ros/${ros_distro}/setup.bash"
	if [ -f "$ros_setup" ]; then
		echo "ROS 2 environment not sourced in this shell - sourcing $ros_setup"
		# shellcheck disable=SC1090
		source "$ros_setup"
	else
		echo "Error: ROS 2 environment not found (expected $ros_setup) and none is sourced." >&2
		echo "Source your ROS 2 setup.bash first, or run this inside a container that has ROS 2 Jazzy installed." >&2
		exit 1
	fi
fi

ros_distro="${ROS_DISTRO:-$ros_distro}"

export PATH="/usr/bin:/bin:/usr/sbin:/sbin:$PATH"
unset PYTHONHOME PYTHONPATH
export PYTHON_EXECUTABLE="/usr/bin/python3"
export COLCON_PYTHON_EXECUTABLE="/usr/bin/python3"

python_version="$($PYTHON_EXECUTABLE -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')"
ros_python_path="/opt/ros/${ros_distro}/lib/python${python_version}/site-packages"
ros_python_local_path="/opt/ros/${ros_distro}/local/lib/python${python_version}/dist-packages"

if [ -d "$ros_python_path" ]; then
	export PYTHONPATH="$ros_python_path"
fi

if [ -d "$ros_python_local_path" ]; then
	export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}$ros_python_local_path"
fi

# Ensure YDLidar SDK is available for ydlidar_ros2_driver (static lib, no sudo needed)
ydlidar_sdk_src="$workspace_dir/src/ydlidar_x3/YDLidar-SDK-master"
ydlidar_sdk_install="$workspace_dir/install/ydlidar_sdk"
if [ -d "$ydlidar_sdk_src" ] && [ ! -f "/usr/local/lib/cmake/ydlidar_sdk/ydlidar_sdkConfig.cmake" ]; then
	if [ ! -f "$ydlidar_sdk_install/lib/cmake/ydlidar_sdk/ydlidar_sdkConfig.cmake" ]; then
		echo "Building YDLidar SDK locally into $ydlidar_sdk_install..."
		cmake -S "$ydlidar_sdk_src" -B "$workspace_dir/build/ydlidar_sdk" \
			-DCMAKE_BUILD_TYPE=Release \
			-DBUILD_EXAMPLES=OFF \
			-DBUILD_TEST=OFF \
			-DCMAKE_INSTALL_PREFIX="$ydlidar_sdk_install"
		cmake --build "$workspace_dir/build/ydlidar_sdk" -j"$(nproc)"
		cmake --install "$workspace_dir/build/ydlidar_sdk"
	fi
	export CMAKE_PREFIX_PATH="$ydlidar_sdk_install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
fi


# get all args to string
# example "arg1 arg2 arg3"
args_str="${@}"

echo "Number of args: $#"

# build packages
echo "Building package(s): $args_str"

if [ $# -eq 0 ]; then
	colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
else
	colcon build --symlink-install --packages-select "$@" --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
fi


