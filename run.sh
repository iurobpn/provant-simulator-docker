#!/usr/bin/env bash
# Launch (or re-enter) the ProVANT development container with Podman.
# Container handling comes from pod_run/pod_start in containers.sh
# (https://codeberg.org/dplagueis/scripts).

PRJ_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
image="provant"
cname="prov"
net="prov-ros-dev"
helper_url="https://codeberg.org/dplagueis/scripts/raw/branch/main/containers.sh"
new=0

usage() {
    cat <<EOF
usage: $0 [-h|--help] [-n|--new] [--] [image] [command [arg...]]

Launch the '$cname' container from image (default: $image) on the Podman
network '$net' and run command in it (default: bash).

  -n, --new   remove an existing '$cname' container and create a new one

If '$cname' is already running, command is run in it with 'podman exec'.
If '$cname' exists but is stopped, it is restarted with the command and image
it was created with; use --new to apply a different image or command.

$PRJ_DIR/shared is mounted at /mnt/shared; the working directory is
/mnt/shared/prov_sim_agents when that folder exists, /mnt/shared otherwise.
\$HOME/.gz and \$HOME/.gazebo are mounted at the same paths in the container.
X11 is forwarded and the GPU is detected; set GPU=auto|nvidia|amd|none to
override the detection.
EOF
}

die() {
    echo "error: $*" >&2
    exit 1
}

while [ $# -gt 0 ]; do
    case "$1" in
        -h|--help)
            usage
            exit 0
            ;;
        -n|--new)
            new=1
            shift
            ;;
        --)
            shift
            break
            ;;
        -*)
            echo "error: unknown option '$1'" >&2
            usage >&2
            exit 2
            ;;
        *)
            break
            ;;
    esac
done
if [ $# -gt 0 ]; then
    image="$1"
    shift
fi
if [ $# -gt 0 ]; then
    cmd=("$@")
else
    cmd=(bash)
fi

echo "PRJ_DIR: $PRJ_DIR"
echo "image: $image"
echo "cmd: ${cmd[*]}"

command -v podman >/dev/null 2>&1 || die "podman is not installed"

# Load pod_run and pod_start: the local scripts checkout, or a cached download.
helper="$HOME/git/scripts/containers.sh"
if [ ! -f "$helper" ]; then
    helper="${XDG_CACHE_HOME:-$HOME/.cache}/provant/containers.sh"
    if [ ! -f "$helper" ]; then
        mkdir -p "$(dirname "$helper")" || die "cannot create $(dirname "$helper")"
        curl -fsSL -o "$helper.part" "$helper_url" \
            || { rm -f "$helper.part"; die "cannot download $helper_url"; }
        mv "$helper.part" "$helper" || die "cannot write $helper"
        echo "[WARN] downloaded $helper_url to $helper"
    fi
fi
# shellcheck source=/dev/null
source "$helper"
for f in pod_run pod_start; do
    declare -F "$f" >/dev/null || die "$f is not defined by $helper"
done

workdir="/mnt/shared"
[ -d "$PRJ_DIR/shared/prov_sim_agents" ] && workdir="/mnt/shared/prov_sim_agents"

if [ "$new" = 1 ] && podman container exists "$cname"; then
    echo "Removing container $cname"
    podman rm -f "$cname" >/dev/null || die "cannot remove container $cname"
fi

if podman container exists "$cname"; then
    if [ "$(podman container inspect -f '{{.State.Running}}' "$cname")" = true ]; then
        echo "Container $cname is running; running '${cmd[*]}' in it"
        tty=(-i)
        [ -t 0 ] && [ -t 1 ] && tty=(-it)
        exec podman exec "${tty[@]}" -w "$workdir" "$cname" "${cmd[@]}"
    fi
    echo "Restarting container $cname with the image and command it was created with."
    echo "The image and command given now are ignored; use --new to recreate it."
    pod_start "$cname"
    exit $?
fi

podman network exists "$net" || podman network create "$net" >/dev/null \
    || die "cannot create network $net"
mkdir -p "$HOME/.gz" "$HOME/.gazebo" || die "cannot create \$HOME/.gz or \$HOME/.gazebo"

echo "Launching container $cname with image $image on network $net"
pod_run --name="$cname" \
    --image="$image" \
    --network="$net" \
    --share="$PRJ_DIR/shared" \
    --workdir="$workdir" \
    --volume="$HOME/.gz:$HOME/.gz:rw" \
    --volume="$HOME/.gazebo:$HOME/.gazebo:rw" \
    -- "${cmd[@]}"
