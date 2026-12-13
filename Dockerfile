# syntax=docker/dockerfile:1
# ROS 2 Lyrical Luth (Ubuntu 26.04 "Resolute") - small multi-stage image.
#
#   build   : ros-base (has colcon) -> builds our ament_python package and
#             unpacks only the UR5e files we need from ur_description
#   test    : runs the unit tests inside the Lyrical image; the build fails if any test fails
#   runtime : ros-core (no compilers, no GUI) + only the packages we use
ARG ROS_DISTRO=lyrical

# --------------------------------------------------------------------------- #
FROM ros:${ROS_DISTRO}-ros-base AS build
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ur_description lists rviz2 and joint_state_publisher_gui as run dependencies
# (for its own visualisation launch files). We only need the URDF/xacro and the
# UR5e config files, so we download the .deb and unpack it without dependencies.
# This keeps Qt/RViz (hundreds of MB) out of the image.
WORKDIR /tmp/ur
RUN apt-get update \
 && apt-get download ros-${ROS_DISTRO}-ur-description \
 && dpkg-deb -x ros-${ROS_DISTRO}-ur-description_*.deb /tmp/ur/root \
 && U=/tmp/ur/root/opt/ros/${ROS_DISTRO}/share/ur_description \
 && rm -rf "$U/meshes" "$U/rviz" "$U/launch" "$U/test" \
 && find "$U/config" -mindepth 1 -maxdepth 1 -type d ! -name ur5e -exec rm -rf {} + \
 && rm -rf /tmp/ur/root/usr /var/lib/apt/lists/*

WORKDIR /app/src/robotics_app
COPY package.xml setup.py setup.cfg ./
COPY resource resource
COPY robotics_app robotics_app
COPY launch launch
COPY config config
COPY iodd iodd
COPY web web
RUN source /opt/ros/${ROS_DISTRO}/setup.bash \
 && cd /app && colcon build --install-base /app/install --event-handlers console_direct- \
 && rm -rf /app/build /app/log

# --------------------------------------------------------------------------- #
FROM build AS test
RUN apt-get update \
 && apt-get install -y --no-install-recommends python3-pytest python3-paho-mqtt python3-yaml python3-numpy \
 && rm -rf /var/lib/apt/lists/*
COPY tests tests
COPY scripts/run_tests.py scripts/e2e_check.py scripts/web_server.py scripts/
RUN python3 scripts/run_tests.py > /tmp/test-report.txt 2>&1; status=$?; cat /tmp/test-report.txt; exit $status

# --------------------------------------------------------------------------- #
FROM ros:${ROS_DISTRO}-ros-core AS runtime
ARG ROS_DISTRO
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-xacro \
      ros-${ROS_DISTRO}-robot-state-publisher \
      ros-${ROS_DISTRO}-controller-manager \
      ros-${ROS_DISTRO}-joint-state-broadcaster \
      ros-${ROS_DISTRO}-joint-trajectory-controller \
      ros-${ROS_DISTRO}-tf2-ros \
      ros-${ROS_DISTRO}-control-msgs \
      python3-paho-mqtt python3-yaml python3-numpy \
      mosquitto mosquitto-clients tini \
 && rm -rf /var/lib/apt/lists/*

COPY --from=build /tmp/ur/root/opt/ros/${ROS_DISTRO} /opt/ros/${ROS_DISTRO}
COPY --from=build /app/install /app/install
# Copying the report makes the runtime image depend on the test stage,
# so `docker compose up --build` always runs the tests first.
COPY --from=test /tmp/test-report.txt /app/test-report.txt
COPY scripts/entrypoint.sh scripts/web_server.py /app/
RUN sed -i 's/\r$//' /app/entrypoint.sh && chmod +x /app/entrypoint.sh

ENV PYTHONUNBUFFERED=1 \
    RCUTILS_COLORIZED_OUTPUT=1 \
    RCUTILS_CONSOLE_OUTPUT_FORMAT="[{severity}] [{name}]: {message}" \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
EXPOSE 1883 9001 8080
STOPSIGNAL SIGINT
ENTRYPOINT ["/usr/bin/tini", "--", "/app/entrypoint.sh"]
