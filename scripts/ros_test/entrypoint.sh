#!/bin/bash

set -e

trap 'last_command=$current_command; current_command=$BASH_COMMAND' DEBUG
trap 'echo "$0: \"${last_command}\" command failed with exit code $?"' ERR

REPOSITORY_NAME=$1

WORKSPACE=/tmp/workspace
COVERAGE=/etc/docker/coverage
COREDUMP=/etc/docker/coredump

echo "$0: installing dependencies using rosdep"

if [ "$REPOSITORY_NAME" = "mrs_uav_flightforge_simulator" ] && [ "$(dpkg --print-architecture)" = "amd64" ]; then
  echo "$0: adding public PPA and installing mrs-flightforge-lite for FlightForge tests"
  curl -s -k --retry 4 --retry-all-errors https://nasmrs.fel.cvut.cz:777/add_ppa_public.sh | bash
  apt-get --no-install-recommends -y install mrs-flightforge-lite
  chmod -R a+rx /opt/flightforge 2>/dev/null || true
  if ! id -u ubuntu >/dev/null 2>&1; then
    useradd -m -s /bin/bash ubuntu
  else
    mkdir -p /home/ubuntu && chown -R ubuntu:ubuntu /home/ubuntu
  fi
  chown -R ubuntu:ubuntu /opt/flightforge 2>/dev/null || true
else
  apt-get update
fi

rosdep install -y -v --rosdistro=$ROS_DISTRO --from-path $WORKSPACE/src || echo "$0: failed to install dependencies using rosdep, the build might fail"

## | ---------------- initialize the workspace ---------------- |

if [ ! -e $WORKSPACE/install ]; then

  echo "$0: workspace not initialized, initializing"

  cd $WORKSPACE

  source /opt/ros/$ROS_DISTRO/setup.bash
  colcon build

fi

## | -------------------- build the package ------------------- |

echo "$0: building the workspace"

cd $WORKSPACE

source $WORKSPACE/install/setup.bash

colcon build --base-paths $WORKSPACE/src/$REPOSITORY_NAME --cmake-args -DENABLE_COVERAGE=true -DENABLE_TESTS=true

source $WORKSPACE/install/setup.bash

## | --- run tests an all ros packages within the repository -- |

echo "$0: running the tests"

cd $WORKSPACE

FAILED=0

colcon test-result --delete-yes

pkgs=$(colcon list -n --base-paths $WORKSPACE/src/$REPOSITORY_NAME)

export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ZENOH_ROUTER_CHECK_ATTEMPTS=2

colcon test --executor sequential --ctest-args --packages-select $pkgs

colcon test-result --all --verbose || FAILED=1

echo "$0: tests finished"

# the node logs go away with the container: keep them and colcon's test logs in the mounted workspace for the workflow to upload
if [[ "$FAILED" -ne 0 ]]; then
  mkdir -p $WORKSPACE/test_logs
  cp -r ~/.ros/log $WORKSPACE/test_logs/ros || echo "$0: no ROS logs to keep"
  # the "latest" links point into /root, which the upload on the runner cannot read
  find $WORKSPACE/test_logs -type l -delete
  cp -rL $WORKSPACE/log/latest_test $WORKSPACE/test_logs/colcon || echo "$0: no colcon test logs to keep"
fi

exit $FAILED
