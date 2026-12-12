#!/usr/bin/env bash

if git rev-parse --is-inside-work-tree &>/dev/null; then
    PRJ_DIR=$(git rev-parse --show-toplevel) #repository root is the project directory
else
    PRJ_DIR=$(pwd) #current directory is the project diretory
fi
echo "PRJ_DIR: $PRJ_DIR"
args=()
image="provant"
cname="prov"
net="prov-ros-dev"
for arg in "$@"; do
    case "$arg" in
        '-h')
            echo 'usage: $0 [image_name]'
            echo 'image_name: default is provant'
            echo ''
            echo 'launches a container of image_name|provant with graphical integration with the host system'
            echo 'shares $PWD/shared/rmf_ws with the container for persistence'
            exit 0
            ;;
        *)
            args+=($arg)
            shift
            ;;
    esac
done
if [ ${#args[@]} -gt 1 ]; then
    image="${args[0]}"
    cmd="${args[1]}"
elif [ ${#args[@]} -eq 1 ]; then
    image="${args[0]}"
    cmd="zsh"
fi

echo "image: $image"
echo "cmd: $cmd"

if ! podman network list | grep -q "prov-ros-dev"; then
    podman network create prov-ros-dev
fi

[ -f $HOME/git/scripts/containers.sh ] && source $HOME/git/scripts/containers.sh
if ! command -v pod_init &> /dev/null; then
    cd /tmp
    [ -f /tmp/containers.sh ] && wget https://codeberg.org/dplagueis/scripts/raw/branch/main/containers.sh
    source /tmp/containers.sh
    echo "[WARN] pod_init script downloaded and sourced"
fi
workdir="/mnt/shared/"
[ -d "$PWD/shared/prov_sim_agents/" ] && workdir="/mnt/shared/prov_sim_agents/"
echo "Launching container $cname with image $image on network $net"
pod_init --name=$cname \
    --image=$image \
    --network=$net \
    --share="$PWD/shared/" \
    --workdir="$workdir" \
    --volume="$HOME/.gazebo:$USER_HOME/.gazebo:rw" $cmd

