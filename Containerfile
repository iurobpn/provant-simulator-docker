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

# build args do not cross stage boundaries: redeclare them here
ARG USER=ubuntu
ARG UID=1000
ARG GID=1000

# add current user, delete standard ubuntu user
RUN set -eux; \
    if [ "${USER}" != "ubuntu" ] && id -u ubuntu >/dev/null 2>&1; then \
        userdel -r ubuntu; \
    fi; \
    if ! id -u "${USER}" >/dev/null 2>&1; then \
        getent group "${GID}" >/dev/null || groupadd -g "${GID}" "${USER}"; \
        useradd -m -u "${UID}" -g "${GID}" -s /bin/bash "${USER}"; \
    fi; \
    for g in video render; do \
        if getent group "$g" >/dev/null; then usermod -aG "$g" "${USER}"; fi; \
    done; \
    echo "${USER} ALL=(ALL) NOPASSWD:ALL" > "/etc/sudoers.d/90-${USER}"; \
    chmod 440 "/etc/sudoers.d/90-${USER}"

USER ${USER}

WORKDIR /mnt/shared/
RUN --mount=type=bind,source=./shared/prov_sim_agents/,target=/mnt/shared/ws,rw \
    bash -c "source /opt/ros/jazzy/setup.bash && rosdep update && cd ws && rosdep install --from-paths /mnt/shared/ws/RMF_ProVANT_Enviroment --ignore-src -y -r"

RUN ln -s /mnt/shared/.bash_history /home/${USER}/.bash_history \
    && ln -s /mnt/shared/.zsh_history /home/${USER}/.zsh_history

ENTRYPOINT []
WORKDIR /mnt/shared/ros2_ws/

