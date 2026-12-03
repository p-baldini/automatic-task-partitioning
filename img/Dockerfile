# Build environment of the robot images (see img/build.sh): arm64 Linux, as the Cubie, so that pixi installs natively
FROM debian:bookworm

ARG PIXI_VERSION
RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates cloud-guest-utils curl e2fsprogs fdisk gdisk rsync \
       systemd xz-utils \
    && rm -rf /var/lib/apt/lists/*
RUN curl -fsSL "https://github.com/prefix-dev/pixi/releases/download/v${PIXI_VERSION}/pixi-aarch64-unknown-linux-musl.tar.gz" \
    | tar -xz -C /usr/local/bin pixi

COPY rootfs /usr/local/share/experiment/rootfs
COPY customize.sh /usr/local/bin/
ENTRYPOINT ["customize.sh"]
