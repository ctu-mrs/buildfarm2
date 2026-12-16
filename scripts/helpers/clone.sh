#!/bin/bash

# Shallow-clones a repository with its submodules. When scripts/pin_refs.py pinned a commit for
# the package at the start of the pipeline, that commit is fetched directly instead of the branch
# head, so every job of the pipeline gets the same commit even if somebody pushes in the meantime.
#
# Usage: clone.sh <url> <branch> <destination> <package name> [pinned refs file]

set -e

trap 'last_command=$current_command; current_command=$BASH_COMMAND' DEBUG
trap 'echo "$0: \"${last_command}\" command failed with exit code $?"' ERR

MY_PATH=`dirname "$0"`
MY_PATH=`( cd "$MY_PATH" && pwd )`

source $MY_PATH/../../ci_scripts/helpers/retry.sh

URL=$1
BRANCH=$2
DESTINATION=$3
PACKAGE=$4
PINNED_REFS=$5

PINNED_SHA=""
if [ -n "$PINNED_REFS" ] && [ -e "$PINNED_REFS" ]; then
  PINNED_SHA=$(awk -v p="$PACKAGE" '$1 == p {print $2}' "$PINNED_REFS")
fi

# chained with &&: retry runs these in an && list, where set -e does not stop at a failed step
clone_branch() {
  rm -rf "$DESTINATION" &&
  git clone "$URL" --recurse-submodules --shallow-submodules --depth 1 --branch "$BRANCH" "$DESTINATION"
}

clone_pinned() {
  rm -rf "$DESTINATION" &&
  git init -q "$DESTINATION" &&
  git -C "$DESTINATION" remote add origin "$URL" &&
  git -C "$DESTINATION" fetch -q --depth 1 origin "$PINNED_SHA" &&
  git -C "$DESTINATION" checkout -q -b "$BRANCH" FETCH_HEAD &&
  git -C "$DESTINATION" submodule update --init --recursive --depth 1
}

if [ -z "$PINNED_SHA" ]; then
  echo "$0: cloning '$PACKAGE' at the head of '$BRANCH'"
  retry 4 clone_branch
else
  echo "$0: cloning '$PACKAGE' at ${PINNED_SHA:0:7}, the head of '$BRANCH' pinned at the start of the pipeline"
  retry 4 clone_pinned
fi
