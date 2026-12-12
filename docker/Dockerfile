# PX4 + MAVROS (ROS 2 Jazzy) image, built on the existing ros2-jazzy-gui image.
FROM ros2-jazzy-gui:latest

ENV DEBIAN_FRONTEND=noninteractive

# dist-upgrade first: the base image's ROS packages are older than the current
# mavros binaries, which otherwise fail with "undefined symbol: diagnostic_updater".
RUN apt-get update && apt-get dist-upgrade -y && apt-get install -y --no-install-recommends \
        ros-jazzy-mavros \
        ros-jazzy-mavros-extras \
        ros-jazzy-mavros-msgs \
        ros-jazzy-rqt \
        ros-jazzy-rqt-common-plugins \
        ros-jazzy-rqt-topic \
        geographiclib-tools \
        usbutils \
        python3-pip \
        python3-venv \
        python3-serial \
    && rm -rf /var/lib/apt/lists/*

# MAVROS needs the GeographicLib geoid/gravity/magnetic datasets.
RUN /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh

# pymavlink + MAVProxy for low-level link debugging (bypassing ROS).
# Isolated venv so pip never touches the Debian python packages ROS 2 depends on.
RUN python3 -m venv /opt/mav \
 && /opt/mav/bin/pip install --no-cache-dir pymavlink MAVProxy pyserial \
 && ln -s /opt/mav/bin/mavproxy.py /usr/local/bin/mavproxy.py

RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
 && echo '[ -f /root/drone_ws/ros_ws/install/setup.bash ] && source /root/drone_ws/ros_ws/install/setup.bash' >> /root/.bashrc

WORKDIR /root/drone_ws
CMD ["/bin/bash"]

LABEL org.opencontainers.image.title="px4-mavros" \
      org.opencontainers.image.description="ROS 2 Jazzy + MAVROS + GeographicLib + MAVProxy/pymavlink for PX4 drones (telemetry / SITL)" \
      org.opencontainers.image.base.name="ubuntu:24.04"
