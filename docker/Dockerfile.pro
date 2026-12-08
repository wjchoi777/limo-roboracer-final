FROM ros:humble-ros-core-jammy

ARG PRO_MAPPING=0

RUN set -e; \
    if [ "$PRO_MAPPING" = 1 ]; then set -- ros-humble-cartographer-ros; else set --; fi; \
    apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
      g++ \
      python3-numpy \
      python3-yaml \
      ros-humble-ackermann-msgs \
      ros-humble-nav2-amcl \
      ros-humble-nav2-lifecycle-manager \
      ros-humble-nav2-map-server \
      ros-humble-tf2-ros-py "$@" \
 && rm -rf /var/lib/apt/lists/*
