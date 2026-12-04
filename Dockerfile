FROM ros:humble-ros-base

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
WORKDIR /opt/osir_ws

COPY docker/interfaces/lifter_interfaces src/lifter_interfaces
COPY magni_dashboard/package.xml src/magni_dashboard/package.xml
COPY x6_state_estimation/package.xml src/x6_state_estimation/package.xml
RUN apt-get update && \
    rosdep update --rosdistro humble && \
    rosdep install --from-paths src --ignore-src --rosdistro humble -y && \
    rm -rf /var/lib/apt/lists/*

COPY magni_dashboard src/magni_dashboard
COPY x6_state_estimation src/x6_state_estimation
RUN source /opt/ros/humble/setup.bash && \
    colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release

COPY docker/entrypoint.sh /opt/osir_ws/entrypoint.sh
ENTRYPOINT ["/bin/bash", "/opt/osir_ws/entrypoint.sh"]
CMD ["ros2", "run", "magni_dashboard", "dashboard"]
