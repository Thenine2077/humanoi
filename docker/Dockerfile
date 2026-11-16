# ROS 2 Jazzy for the Raspberry Pi 5 (Raspberry Pi OS + Docker)
# No Gazebo (simulation runs on the PC); RViz + MoveIt for posing the arms on the Pi's screen; foxglove_bridge for viewing in a browser
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher \
      ros-jazzy-xacro \
      ros-jazzy-teleop-twist-keyboard \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-slam-toolbox \
      ros-jazzy-foxglove-bridge \
      python3-serial \
    && rm -rf /var/lib/apt/lists/*

# Orbbec Astra Pro camera (ros2_astra_camera): driver dependencies + libuvc (built from source)
# libuvc must find libjpeg at build time, otherwise MJPEG color frames can't be decoded
RUN apt-get update && apt-get install -y --no-install-recommends \
      git cmake build-essential pkg-config \
      libusb-1.0-0-dev libjpeg-dev libgflags-dev libgoogle-glog-dev libeigen3-dev \
      ros-jazzy-camera-info-manager \
      ros-jazzy-cv-bridge \
      ros-jazzy-image-geometry \
      ros-jazzy-image-publisher \
      ros-jazzy-image-transport \
      ros-jazzy-compressed-image-transport \
      ros-jazzy-tf2-eigen \
      ros-jazzy-tf2-sensor-msgs \
    && git clone --depth 1 --branch v0.0.7 https://github.com/libuvc/libuvc.git /tmp/libuvc \
    && cmake -S /tmp/libuvc -B /tmp/libuvc/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/libuvc/build -j4 \
    && cmake --install /tmp/libuvc/build \
    && ldconfig \
    && rm -rf /tmp/libuvc /var/lib/apt/lists/*

# The Astra Pro driver is built in /opt/astra_ws (not in ros2_ws, because the PC/WSL has no libuvc)
# Pinned commit + astra_jazzy.patch fixes headers/APIs that changed in Jazzy (upstream targets Humble)
# Start the camera: ros2 launch astra_camera astra_pro.launch.xml
ARG ASTRA_COMMIT=f7e71d9ce806e788cb48d8580aac2c778fba4214
COPY docker/astra_jazzy.patch /tmp/astra_jazzy.patch
RUN mkdir -p /opt/astra_ws/src/ros2_astra_camera \
    && cd /opt/astra_ws/src/ros2_astra_camera \
    && git init -q \
    && git fetch -q --depth 1 https://github.com/orbbec/ros2_astra_camera.git ${ASTRA_COMMIT} \
    && git checkout -q FETCH_HEAD \
    && git apply /tmp/astra_jazzy.patch \
    && rm -rf .git /tmp/astra_jazzy.patch \
    && . /opt/ros/jazzy/setup.sh \
    && cd /opt/astra_ws \
    && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && rm -rf build log

# AR4 arms (ar_description / ar_hardware_interface / ar_program packages from ar4_ws on the PC)
# ros2_control + controllers: controller_manager, joint_trajectory_controller, joint_state_broadcaster
# libboost-system-dev: ar_hardware_interface uses boost::asio for serial to the Teensy
# Deliberately the last layer — all earlier layers (including the camera driver build) stay cached
# MoveIt + RViz: pose the real arms on the Pi's screen via Raspberry Pi Connect (scripts/arm_moveit.sh) — adds only ~73 MB
# teensy-loader-cli: flash the arms' Teensy firmware from the Pi without moving cables · avrdude: flash the base's Mega from the Pi
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      libboost-system-dev \
      ros-jazzy-moveit-ros-move-group \
      ros-jazzy-moveit-ros-visualization \
      ros-jazzy-moveit-planners-ompl \
      ros-jazzy-moveit-kinematics \
      ros-jazzy-moveit-simple-controller-manager \
      ros-jazzy-rviz2 \
      teensy-loader-cli \
      avrdude \
    && rm -rf /var/lib/apt/lists/*

# Rock-paper-scissors game (ros2_ws/src/humanoi_games): rustypot = AmazingHand control, mediapipe = player hand tracking
# mediapipe is installed with --no-deps: its dependencies drag in numpy 2 + opencv-contrib over apt's numpy 1.26 / cv2
# that ROS uses (anything built against numpy 1 would break) — at import it needs absl-py, flatbuffers, certifi and
# matplotlib (taken from apt, built against the system numpy 1.26)
RUN apt-get update && apt-get install -y --no-install-recommends python3-pip python3-matplotlib \
    && pip3 install --break-system-packages --no-cache-dir rustypot==1.13.1 \
    && pip3 install --break-system-packages --no-cache-dir --no-deps \
         mediapipe==1.1.1 "absl-py~=2.3" "flatbuffers~=25.9" certifi \
    && rm -rf /var/lib/apt/lists/*

# Show greeter (humanoi_vision/greeter): OpenCV's frontal-face Haar cascades (opencv-data) — face detection on the CPU
RUN apt-get update && apt-get install -y --no-install-recommends opencv-data \
    && rm -rf /var/lib/apt/lists/*

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh \
    && echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc \
    && echo 'source /opt/astra_ws/install/setup.bash' >> /root/.bashrc \
    && echo '[ -f /humanoi_ws/install/setup.bash ] && source /humanoi_ws/install/setup.bash' >> /root/.bashrc

WORKDIR /humanoi_ws
ENTRYPOINT ["/entrypoint.sh"]
CMD ["sleep", "infinity"]
