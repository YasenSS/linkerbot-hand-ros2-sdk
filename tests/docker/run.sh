#!/usr/bin/env bash
set -euo pipefail

ros_distro=${1:?Usage: bash tests/docker/run.sh humble|jazzy TRANSPORT_SOURCE HAND_SOURCE}
case "$ros_distro" in
  humble|jazzy) ;;
  *) echo "Supported distributions: humble, jazzy" >&2; exit 2 ;;
esac
transport_source=$(realpath "${2:?Provide the Transport main source directory}")
hand_source=$(realpath "${3:?Provide the Hand Python main source directory}")
repo_root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
test_image="linkerbot-hand-ros-test:${ros_distro}"
base_image=${ROS_TEST_BASE_IMAGE:-ros:${ros_distro}-ros-base}

docker build --network "${ROS_TEST_BUILD_NETWORK:-default}" \
  --build-arg HTTP_PROXY --build-arg HTTPS_PROXY --build-arg NO_PROXY \
  --build-arg "ROS_IMAGE=${base_image}" \
  -f "${repo_root}/tests/docker/Dockerfile" -t "$test_image" "$repo_root"
docker run --rm --init \
  --env "EXPECTED_ROS_DISTRO=${ros_distro}" \
  --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-87}" \
  --mount "type=bind,source=${repo_root},target=/sources/ros,readonly" \
  --mount "type=bind,source=${transport_source},target=/sources/transport,readonly" \
  --mount "type=bind,source=${hand_source},target=/sources/hand,readonly" \
  "$test_image"
