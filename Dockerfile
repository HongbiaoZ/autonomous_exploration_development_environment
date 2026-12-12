# CMU Autonomous Exploration Development Environment (ICRA 2022), noetic branch
# + TARE exploration planner -- headless Gazebo demo, CPU only, ROS 1 Noetic.
#
# Build (host network: large Google Drive download of the environment models):
#   docker build --network=host --progress=plain -t osrr/hongbiaoz__autonomous_exploration_development_environment:demo .
# Run (default: TARE explores the 'garage' environment until it reports completion;
# prints explored volume / traveling distance over time and "[demo] RESULT: ..."):
#   docker run --rm --name osrr_aede -e ROS_DOMAIN_ID=246 osrr/hongbiaoz__autonomous_exploration_development_environment:demo
# Options (environment variables):
#   MODE=tare|waypoint     tare = TARE planner exploration; waypoint = waypoint_example on garage
#   WORLD=garage|indoor    environment model (others: build with --build-arg ENVS="garage indoor tunnel ...")
#   TIMEOUT=2400           max simulated seconds (time since the vehicle starts moving)
#   PRINT_EVERY=60         progress print period (sim s)
#   ROS_DOMAIN_ID=N        ROS master on port 11300+N, Gazebo master on 11345+N
#   -v $PWD/out:/tmp/demo  keep logs, metrics file, trajectory and curve.csv
FROM osrf/ros:noetic-desktop-full

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      curl unzip git ca-certificates libusb-dev \
    && rm -rf /var/lib/apt/lists/*

# Repository packages (waypoint_rviz_plugin and ps3joy are GUI/hardware only and not needed headless)
COPY src /ws/src
RUN rm -rf /ws/src/waypoint_rviz_plugin /ws/src/joystick_drivers/ps3joy

# Environment models: same Google Drive file as src/vehicle_simulator/mesh/download_environments.sh
# (that script scrapes a file name from the warning page, which no longer works; confirm=t does).
ARG ENVS="garage indoor"
RUN cd /tmp && curl -sSL -o env.zip \
      "https://drive.usercontent.google.com/download?id=1V4MWCD3qYLr3RFLLATbqAh_lXKcCU39C&confirm=t" \
    && cd /ws/src/vehicle_simulator/mesh && for e in ${ENVS}; do unzip -q /tmp/env.zip "$e/*"; done \
    && rm /tmp/env.zip && ls /ws/src/vehicle_simulator/mesh

# TARE planner (companion repository of the paper), melodic-noetic branch, pinned
ARG TARE_COMMIT=4450059
RUN git clone -b melodic-noetic https://github.com/caochao39/tare_planner.git /tmp/tare \
    && cd /tmp/tare && git checkout ${TARE_COMMIT} && mv src/tare_planner /ws/src/ && rm -rf /tmp/tare

RUN source /opt/ros/noetic/setup.bash && cd /ws \
    && catkin_make -j3 -DCMAKE_BUILD_TYPE=Release 2>&1 | tail -n 30 \
    && test -x devel/lib/vehicle_simulator/vehicleSimulator \
    && test -x devel/lib/local_planner/localPlanner \
    && test -x devel/lib/tare_planner/tare_planner_node

COPY docker /ws/docker
RUN chmod +x /ws/docker/*.sh /ws/docker/*.py
ENV GAZEBO_MODEL_DATABASE_URI=""
WORKDIR /ws
ENTRYPOINT ["/ws/docker/run_demo.sh"]
