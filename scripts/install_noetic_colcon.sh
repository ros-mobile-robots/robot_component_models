#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 ROS Mobile Robots
# SPDX-License-Identifier: BSD-3-Clause
# Only for CI's ros:noetic-ros-base container. Its only ROS apt source is the Noetic snapshot.
# This script replaces the snapshot with packages.ros.org for Ubuntu Focal and installs colcon.
set -euo pipefail

releases=https://github.com/ros-infrastructure/ros-apt-source/releases/download
version=1.3.0
sha256=33a491f72e4e25491f8511c173526bb20ce84ff9faf596158f178f4900da5df1
deb=$(mktemp --suffix=.deb)
trap 'rm -f "$deb"' EXIT

curl -fsSL -o "$deb" "$releases/$version/ros-apt-source_$version.focal_all.deb"
printf '%s  %s\n' "$sha256" "$deb" | sha256sum --check -

rm -f /etc/apt/sources.list.d/ros1-snapshots.list
dpkg -i "$deb"
apt-get update
apt-get install -y python3-colcon-common-extensions
