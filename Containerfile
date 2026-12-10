FROM osrf/ros:jazzy-desktop-full as BASE_ROS

ARG USER=ubuntu
ARG UID=1000

RUN apt-get update \
    && apt-get dist-upgrade -y \
    && apt-get install --yes \
    gpg \
    wget \
    curl \
    git \
    cmake \
    build-essential \
    mesa-utils \
    python3-pip \
    xterm \
    qtchooser \
    libmsgsl-dev \
    software-properties-common \
    vim \
    tmux \
    sudo \
    manpages-dev \
    gfortran \
    patch \
    pkg-config \
    coinor-libipopt-dev \
    liblapack-dev \
    libmetis-dev \
    libopenblas-dev \
    file \
    bash-completion \
    lf \
    ros-jazzy-ament-cmake-clang-format \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    python3-opencv \
    python3-dev \
    libeigen3-dev \
    python3-aiohttp \
    python3-numpy \
    python3-pip \
    python3-av \
    python3-fastapi \
    python3-pytest \
    python3-scipy \
    libcurl4-openssl-dev \
    python3-uvicorn \
    python3-pyproj \
    python3-pydantic \
    zlib1g-dev \
    python3-aiohttp-cors \
    python3-flask-socketio \
    python3-yaml \
    python3-requests \
    libarmadillo-dev \
    python3-aiortc \
    blender \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --break-system-packages --upgrade conan ninja cmake nudged eclipse-zenoh pycdr2 rosbags

COPY ./install-*.sh /tmp
RUN /tmp/install-gcc.sh \
    && /tmp/install-casadi.sh \
    && /tmp/install-boost.sh \
    && sudo rm -f /tmp/install-*.sh

FROM BASE_ROS as FINAL_ROS

# add current user, delete standard ubuntu user
RUN bash -c "[[ \"${USER}\" != \"ubuntu\" ]] && userdel ubuntu || true" \
    && bash -c "! id ${USER} > /dev/null 2> /dev/null && useradd -u ${UID} -m ${USER} && echo \"${USER} ALL=(ALL) NOPASSWD:ALL\" | sudo tee /etc/sudoers.d/90-${USER}" \
    && usermod -a -G video || true \
    && usermod -a -G render || true

USER ${USER}
RUN sudo chmod 440 /etc/sudoers

WORKDIR /mnt/shared/
RUN --mount=type=bind,source=./shared/prov_sim_agents/,target=/mnt/shared/ws,rw \
    bash -c "source /opt/ros/jazzy/setup.bash && rosdep update && rosdep install --from-paths /mnt/shared/ws/RMF_ProVANT_Enviroment --ignore-src -y -r"

RUN ln -s /mnt/shared/.bash_history /home/${USER}/.bash_history \
    && ln -s /mnt/shared/.zsh_history /home/${USER}/.zsh_history

COPY ./shared/.prov /home/${USER}/

ENTRYPOINT []
WORKDIR /mnt/shared/ros2_ws/

