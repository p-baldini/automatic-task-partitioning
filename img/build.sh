#!/usr/bin/env bash
# Builds flashable microSD images of the Radxa Cubie A7S running the experiment on a physical Thymio, one per robot.
#
# Usage: WIFI_SSID=<ssid> WIFI_PASSWORD=<password> img/build.sh <robot id>...
#   e.g. WIFI_SSID=lab WIFI_PASSWORD=secret img/build.sh 0 1 2   ->   build_image/thymio-{0,1,2}.img
# Optional environment: ROS_DOMAIN_ID (default 0), IMAGE_GROWTH (space added for the experiment, default 4G),
#   BASE_URL (the Radxa OS image, default the A733 bullseye CLI r6 release), PIXI_VERSION (default 0.84.2).
# Requires Docker (Docker Desktop on macOS): the build runs in a privileged arm64 Linux container, natively on Apple
# silicon; downloads are cached in the Docker volume experiment-image-cache.
#
# Robot <id> boots as thymio-<id> (user radxa, password radxa), joins the Wi-Fi, and runs the nodes of thymio_<id>
# (systemd service experiment, logs: journalctl -u experiment) whenever its Thymio is plugged in.
set -euo pipefail

(( $# > 0 )) || { sed -n '2,12p' "$0"; exit 1; }
: "${WIFI_SSID:?set WIFI_SSID}" "${WIFI_PASSWORD:?set WIFI_PASSWORD}"
REPOSITORY=$(cd "$(dirname "$0")/.." && pwd)
TAG=experiment-image-builder

docker build --platform linux/arm64 --build-arg "PIXI_VERSION=${PIXI_VERSION:-0.84.2}" -t "$TAG" "$REPOSITORY/img"
mkdir -p "$REPOSITORY/build_image"
docker run --rm --privileged --platform linux/arm64 \
    -v "$REPOSITORY:/project:ro" -v "$REPOSITORY/build_image:/out" -v experiment-image-cache:/cache \
    -e WIFI_SSID -e WIFI_PASSWORD \
    -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}" \
    -e "IMAGE_GROWTH=${IMAGE_GROWTH:-4G}" \
    -e "BASE_URL=${BASE_URL:-https://github.com/radxa-build/radxa-a733/releases/download/rsdk-r6/radxa-a733_bullseye_cli_r6.output_512.img.xz}" \
    "$TAG" "$@"
