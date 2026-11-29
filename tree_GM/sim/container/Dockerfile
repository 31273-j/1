FROM ros:noetic-ros-base-focal AS runtime
# 容器内的 APT 遇到瞬时断线时重试。先更新索引，再放回上次完整下载的包；
# Ubuntu 基础镜像在 apt-get update 完成时会清理 archives 目录。
RUN printf '%s\n' 'Acquire::Retries "5";' > /etc/apt/apt.conf.d/80-tree-gm-retries && apt-get update
COPY apt-archives/ /var/cache/apt/archives/
RUN apt-get install -y --no-install-recommends \
        gazebo11 ros-noetic-gazebo-ros ros-noetic-gazebo-plugins \
        libgl1-mesa-dri libglx-mesa0 mesa-utils fonts-dejavu-core \
    && rm -rf /var/lib/apt/lists/*

FROM runtime AS build
RUN apt-get update && apt-get install -y --no-install-recommends \
        git ca-certificates build-essential cmake pkg-config libgazebo11-dev \
        gawk libtool python-is-python3 python3-dev python3-empy python3-future \
        python3-lxml python3-numpy python3-pexpect python3-pip python3-psutil \
        python3-pyparsing python3-serial python3-setuptools python3-yaml \
    && rm -rf /var/lib/apt/lists/* \
    && useradd -m builder
USER builder
WORKDIR /home/builder
# ArduPilot 4.6.3 的模板生成工具使用 EmPy 3.3.4；随源码的 DroneCAN 子模块提供 DSDL 定义。
RUN python3 -m pip install --user --no-cache-dir empy==3.3.4
# 固定与 Classic 11 通信的插件和 Copter-4.6.3。编译发生在容器内部。
ARG GAZEBO_PLUGIN_REV=a28cab40f939a42d4845390ed5ace6d36618385c
ARG COPTER_REV=92b0cd788ec29406f26c6f9c31d5ceedbd1cc538
# 本地包保留上游源码、构建文件、许可证和 Git blob 校验记录，编译此插件时可离线。
COPY --chown=builder:builder gazebo-plugin-${GAZEBO_PLUGIN_REV}.tar.gz /tmp/gazebo-plugin.tar.gz
RUN echo '64787ff58d1b8dbcff7b987df20ec8e7f0dc9dd263a560dee9d3244269690ea5  /tmp/gazebo-plugin.tar.gz' | sha256sum -c - && \
    mkdir plugin && cd plugin && tar -xzf /tmp/gazebo-plugin.tar.gz && \
    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && \
    cmake --build build --target ArduPilotPlugin --parallel 2 && \
    install -D build/libArduPilotPlugin.so /home/builder/dist/libArduPilotPlugin.so && \
    cd .. && rm -rf plugin
# 只编译板端已校验的工作树。包含 Git 元数据，供 Waf 获取版本；构建阶段无需联网拉取源码。
COPY --chown=builder:builder ardupilot-${COPTER_REV}/ /home/builder/ardupilot/
RUN cd ardupilot && test "$(git rev-parse HEAD)" = "$COPTER_REV" && \
    git submodule status --recursive > /tmp/tree-gm-module-status && \
    ! grep -E '^[+U-]' /tmp/tree-gm-module-status && \
    ./waf configure --board sitl --no-submodule-update && ./waf copter -j2 && \
    install -D build/sitl/bin/arducopter /home/builder/dist/arducopter && \
    strip /home/builder/dist/arducopter && \
    cp -r Tools/autotest/default_params /home/builder/dist/params && \
    cd .. && rm -rf ardupilot

FROM runtime
COPY --from=build /home/builder/dist/libArduPilotPlugin.so /opt/ros/noetic/lib/
COPY --from=build /home/builder/dist/arducopter /usr/local/bin/
COPY --from=build /home/builder/dist/params /opt/tree_gm/params
# 构建时检查加载器和实际使用的相机、IMU、升阻力插件，错误直接留在构建日志。
RUN set -e; . /opt/ros/noetic/setup.sh; \
    . /usr/share/gazebo-11/setup.sh; \
    lift_plugin="$(find /usr/lib -name libLiftDragPlugin.so -print -quit)"; \
    for file in /usr/local/bin/arducopter /opt/ros/noetic/lib/libArduPilotPlugin.so \
        /opt/ros/noetic/lib/libgazebo_ros_camera.so /opt/ros/noetic/lib/libgazebo_ros_depth_camera.so \
        /opt/ros/noetic/lib/libgazebo_ros_imu_sensor.so \
        "$lift_plugin"; do \
        test -r "$file"; ldd "$file" > /tmp/tree-gm-ldd; \
        if grep -F 'not found' /tmp/tree-gm-ldd; then exit 1; fi; \
    done; rm /tmp/tree-gm-ldd; arducopter --help >/dev/null
