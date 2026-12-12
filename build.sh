#!/bin/bash
set -e

if [ "$1" = '-h' ]; then
    echo 'usage: $0 [-u username] [image_name]'
    echo 'image_name: default is provant'
    echo '-u username: add username to the image instead of the default user (current host user)'
    echo ''
    echo 'builds the docker image with image_name name and use the current'
    echo 'username and uid/gid to create a user inside the image'
    echo 'also tags the BASE_ROS stage (no user changes) as image_name-base'
    exit 0
fi
if [ "$1" = '-u' ]; then
    shift
    user_cmd="--build-arg USER=$1"
    shift
else
    user_cmd="--build-arg USER=$USER --build-arg UID=$(id -u) --build-arg GID=$(id -g)"
fi
if [ -z "$1" ]; then
    image=provant
else
    image=$1
fi

echo "image: $image user cmd: $user_cmd"
podman build -t $image $user_cmd -f Containerfile .
podman build --target BASE_ROS -t "${image}-base" $user_cmd -f Containerfile .
