ARG BASE_IMAGE=alin-uav-follow-sim:jazzy
FROM ${BASE_IMAGE}
USER root
RUN apt-get update \
    && apt-get install -y --no-install-recommends ros-jazzy-rviz2 \
    && rm -rf /var/lib/apt/lists/*
