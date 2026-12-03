#!/usr/bin/env bash
# Runs in the build container (see img/build.sh): adds the experiment to the Radxa OS image, then copies it per robot.
# Mounts: /project (the repository, read only), /out (the images), /cache (downloads and work files, kept across runs).
# Arguments: the robot ids. Environment: BASE_URL, IMAGE_GROWTH, ROS_DOMAIN_ID, WIFI_SSID, WIFI_PASSWORD.
set -euo pipefail

PROJECT=/opt/experiment  # in the container as on the robot: pixi environments cannot be moved
ROOT=/mnt/rootfs
IMAGE=/cache/work/experiment.img
ROBOT_IMAGE=/cache/work/robot.img
export PIXI_CACHE_DIR=/cache/pixi
LOOP=""

log() { echo ">>> $*"; }
die() { echo "error: $*" >&2; exit 1; }

# The root file system is the last partition: a loop device over its bytes (no partition devices in a container)
attach_root() {
    local start sectors
    PARTITION=$(partx -g -o NR "$1" | tail -n 1 | tr -d ' ')
    read -r start sectors < <(partx -g -o START,SECTORS -n "$PARTITION" "$1")
    LOOP=$(losetup -f --show -o $((start * 512)) --sizelimit $((sectors * 512)) "$1")
}

mount_root() {
    attach_root "$1"
    mkdir -p "$ROOT"
    mount "$LOOP" "$ROOT"
}

unmount_root() {
    ! mountpoint -q "$ROOT" || umount "$ROOT"
    losetup -d "$LOOP"
    LOOP=""
}
trap '[[ -z $LOOP ]] || unmount_root' EXIT

download_base() {
    BASE=/cache/$(basename "$BASE_URL" .xz)
    if [[ ! -f $BASE ]]; then
        log "downloading $BASE_URL"
        curl -fL "$BASE_URL" | xz -d > "$BASE.part"
        mv "$BASE.part" "$BASE"
    fi
}

# The experiment, with its pixi environment and its ROS packages built, in $PROJECT (of the container)
install_experiment() {
    log "installing the experiment"
    rsync -a --filter=':- .gitignore' --exclude=.git /project/ "$PROJECT/"
    cd "$PROJECT"
    pixi install --locked -e robot
    pixi run --locked -e robot build-ros
}

# The base image, with room for the experiment, and the experiment installed as a systemd service of the user radxa
make_base_image() {
    log "preparing the base image"
    mkdir -p "$(dirname "$IMAGE")"
    cp --sparse=always "$BASE" "$IMAGE"
    truncate -s "+$IMAGE_GROWTH" "$IMAGE"
    sgdisk -e "$IMAGE" > /dev/null  # moves the backup GPT header to the new end
    growpart "$IMAGE" "$(partx -g -o NR "$IMAGE" | tail -n 1 | tr -d ' ')"
    attach_root "$IMAGE"
    e2fsck -fy "$LOOP" || (( $? < 4 ))  # 1 and 2: errors corrected
    resize2fs "$LOOP"
    mkdir -p "$ROOT"
    mount "$LOOP" "$ROOT"

    local owner
    owner=$(awk -F: '$1 == "radxa" { print $3 ":" $4 }' "$ROOT/etc/passwd")
    [[ -n $owner ]] || die "the image has no user radxa"
    [[ -d $ROOT/etc/NetworkManager/system-connections ]] || die "the image has no NetworkManager"
    rsync -a "$PROJECT/" "$ROOT$PROJECT/"
    chown -R "$owner" "$ROOT$PROJECT"
    install -m 755 /usr/local/bin/pixi "$ROOT/usr/local/bin/pixi"
    rsync -a --chown=root:root /usr/local/share/experiment/rootfs/ "$ROOT/"
    systemctl --root="$ROOT" enable experiment.service
    unmount_root
}

# A copy of the base image for robot $1: hostname thymio-$1, its id and ROS domain, and the Wi-Fi
make_robot_image() {
    log "image of robot $1"
    cp --sparse=always "$IMAGE" "$ROBOT_IMAGE"
    mount_root "$ROBOT_IMAGE"
    echo "thymio-$1" > "$ROOT/etc/hostname"
    sed -i '/^127\.0\.1\.1\s/d' "$ROOT/etc/hosts"
    printf '127.0.1.1\tthymio-%s\n' "$1" >> "$ROOT/etc/hosts"
    printf 'ROBOT_ID=%s\nROS_DOMAIN_ID=%s\n' "$1" "$ROS_DOMAIN_ID" > "$ROOT/etc/experiment.env"
    install -m 600 /dev/stdin "$ROOT/etc/NetworkManager/system-connections/experiment.nmconnection" <<EOF
[connection]
id=experiment
type=wifi
autoconnect=true

[wifi]
mode=infrastructure
ssid=$WIFI_SSID

[wifi-security]
key-mgmt=wpa-psk
psk=$WIFI_PASSWORD

[ipv4]
method=auto

[ipv6]
method=auto
EOF
    unmount_root
    cp --sparse=always "$ROBOT_IMAGE" "/out/thymio-$1.img"
}

(( $# > 0 )) || die "no robot id given"
download_base
install_experiment
make_base_image
for id in "$@"; do
    make_robot_image "$id"
done
rm -f "$IMAGE" "$ROBOT_IMAGE"
log "done: $(printf 'thymio-%s.img ' "$@")"
