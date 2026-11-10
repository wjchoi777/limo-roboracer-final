FROM yspark98/limo1_humble

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-humble-cartographer-ros \
      ros-humble-nav2-amcl \
      ros-humble-nav2-map-server \
      ros-humble-nav2-lifecycle-manager \
      ros-humble-ackermann-msgs \
      python3-numpy \
      python3-yaml \
 && rm -rf /var/lib/apt/lists/* \
 && apt-get clean
