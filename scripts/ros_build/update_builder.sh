#!/bin/bash

set -e

trap 'last_command=$current_command; current_command=$BASH_COMMAND' DEBUG
trap 'echo "$0: \"${last_command}\" command failed with exit code $?"' ERR

# get the path to this script
MY_PATH=`dirname "$0"`
MY_PATH=`( cd "$MY_PATH" && pwd )`

REPO_PATH=$MY_PATH/../..
source $REPO_PATH/ci_scripts/helpers/retry.sh

## | -------------------------- args -------------------------- |

# INPUTS
DEBS_FOLDER=$1
BASE_IMAGE=$2 # unused since the image is no longer squashed onto the base, kept for the callers
DOCKER_IMAGE=$3

[ -z $RUN_LOCALLY ] && RUN_LOCALLY=false

# default for testing

[ -z $DEBS_FOLDER ] && DEBS_FOLDER=/tmp/debs
[ -z $BASE_IMAGE ] && BASE_IMAGE=ctumrs/ros_jazzy:latest
[ -z $DOCKER_IMAGE ] && DOCKER_IMAGE=jazzy_builder

## | ----------------------------  ---------------------------- |

# The debs accumulate in the artifacts over the build groups. baked_debs.txt lists the ones
# already in the builder image, so a group that built nothing new skips the update.
BAKED_DEBS=$DEBS_FOLDER/baked_debs.txt
touch $BAKED_DEBS

NEW_DEBS=$(comm -23 <(ls $DEBS_FOLDER | grep '\.deb$' | sort) <(sort -u $BAKED_DEBS))

if [ -z "$NEW_DEBS" ]; then
  echo "$0: no new debs since the last update, leaving the builder image as it is"
  exit 0
fi

echo "$0: new debs:"
echo "$NEW_DEBS"

$REPO_PATH/ci_scripts/helpers/wait_for_docker.sh

if ! $RUN_LOCALLY; then

  echo "$0: logging in to docker registry"

  retry 4 bash -c "echo $PUSH_TOKEN | docker login ghcr.io -u ctumrsbot --password-stdin"

fi

docker buildx use default

echo "$0: loading cached builder docker image"

if ! $RUN_LOCALLY; then

  retry 4 docker pull ghcr.io/ctu-mrs/buildfarm2:$DOCKER_IMAGE
  docker tag ghcr.io/ctu-mrs/buildfarm2:$DOCKER_IMAGE $DOCKER_IMAGE

fi

# the Dockerfile installs the debs from new_debs in the build context
rm -rf /tmp/new_debs
mkdir -p /tmp/new_debs
for DEB in $NEW_DEBS; do
  cp $DEBS_FOLDER/$DEB /tmp/new_debs/
done

echo "$0: updating the builder docker image"

tar -czh -C $MY_PATH Dockerfile -C /tmp new_debs | docker build - --file Dockerfile --build-arg BUILDER_IMAGE=${DOCKER_IMAGE} --tag ${DOCKER_IMAGE} --progress plain

echo "$0: exporting the builder docker image as ${DOCKER_IMAGE}"

if ! $RUN_LOCALLY; then

  docker tag $DOCKER_IMAGE ghcr.io/ctu-mrs/buildfarm2:$DOCKER_IMAGE
  retry 4 docker push ghcr.io/ctu-mrs/buildfarm2:$DOCKER_IMAGE

fi

echo "$NEW_DEBS" >> $BAKED_DEBS
