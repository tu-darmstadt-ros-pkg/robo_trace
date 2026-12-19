# RoboTrace (RAL 2022) - headless replication image (ROS 1 Melodic, CPU only).
#
# Builds robo_trace, robo_trace_msgs, robo_trace_openssl_plugin and
# robo_trace_ui_adaptor against the MongoDB C/C++ drivers (built from source) and
# ros_babel_fish, and bundles a MongoDB Community server 4.4 (official free .deb).
# robo_trace_ui (an RViz panel) is not built because it needs a display.
#
# Usage:
#   docker build --progress=plain -t osrr/tu-darmstadt-ros-pkg__robo_trace:demo .
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=101 \
#       --name osrr_robo_trace osrr/tu-darmstadt-ros-pkg__robo_trace:demo
#
# The default command (docker/run_demo.bash) starts mongod and roscore, records
# synthetic camera/lidar/IMU/TF streams with the paper's experiment-A pipeline
# (marshalling, partial AES-256-CBC encryption, SHA-256 hash chain, RSA signature),
# checks the stored documents (counts, encryption, independently recomputed hash chain),
# replays the recording with `play`, compares the replayed bytes with the originals and
# prints "[demo] RESULT: PASS|FAIL". Keep the outputs with -v <dir>:/out -e DEMO_OUT=/out.
# Environment variables: DEMO_DURATION [20] seconds, DEMO_OUT [mktemp -d].
# Three upstream bugs in partial encryption/decryption are fixed by docker/patches
# (build with --build-arg APPLY_FIXES=0 to reproduce the unpatched behaviour).
FROM ros:melodic-ros-base-bionic

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3

# The image's apt source (snapshots.ros.org/melodic/final) now answers 403 for the
# package index; packages.ros.org still serves Melodic for bionic.
ADD https://raw.githubusercontent.com/ros/rosdistro/master/ros.key /tmp/ros.key
RUN gpg --dearmor -o /usr/share/keyrings/ros-archive-keyring.gpg /tmp/ros.key \
    && rm /tmp/ros.key \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu bionic main" \
        > /etc/apt/sources.list.d/ros1-latest.list \
    && rm -f /etc/apt/sources.list.d/ros1-snapshots.list

# ROS dependencies, build tools and Python tools.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget ca-certificates pkg-config \
        libssl-dev libsasl2-dev zlib1g-dev libsnappy-dev libzstd-dev \
        libboost-program-options-dev libboost-regex-dev \
        ros-melodic-pluginlib ros-melodic-nodelet ros-melodic-actionlib ros-melodic-roslib ros-melodic-ddynamic-reconfigure \
        ros-melodic-rosgraph-msgs ros-melodic-std-srvs ros-melodic-sensor-msgs \
        ros-melodic-geometry-msgs ros-melodic-tf2-msgs ros-melodic-actionlib-msgs \
        ros-melodic-message-generation ros-melodic-message-runtime \
        ros-melodic-rostopic ros-melodic-rosbag \
        libcurl4 python3-pymongo python3-yaml \
        python-pymongo python-numpy \
    && rm -rf /var/lib/apt/lists/*

# MongoDB Community server 4.4 (free .deb from repo.mongodb.org). Ubuntu's own mongodb 3.6
# is too old: the player's find() passes allowDiskUse, which servers < 4.4 reject.
ARG MONGOD_DEB=mongodb-org-server_4.4.29_amd64.deb
ARG MONGOD_SHA256=61da9fc7cf6f2f9b01eaf0504c9a16bbddac980b275d060b4bd3310a5c6b45c3
RUN wget -q https://repo.mongodb.org/apt/ubuntu/dists/bionic/mongodb-org/4.4/multiverse/binary-amd64/${MONGOD_DEB} \
    && echo "${MONGOD_SHA256}  ${MONGOD_DEB}" | sha256sum -c - \
    && dpkg -i ${MONGOD_DEB} && rm ${MONGOD_DEB}

# MongoDB C driver and C++ driver from source; RoboTrace calls string_view::to_string(),
# so bsoncxx must use the mnmlstc/core polyfill (the Linux default), not std::string_view.
ARG MONGOC_VERSION=1.17.7
ARG MONGOCXX_VERSION=3.6.7
WORKDIR /opt/build
RUN wget -q https://github.com/mongodb/mongo-c-driver/releases/download/${MONGOC_VERSION}/mongo-c-driver-${MONGOC_VERSION}.tar.gz \
    && tar xzf mongo-c-driver-${MONGOC_VERSION}.tar.gz \
    && mkdir mongo-c-build && cd mongo-c-build \
    && cmake ../mongo-c-driver-${MONGOC_VERSION} \
        -DCMAKE_BUILD_TYPE=Release -DENABLE_AUTOMATIC_INIT_AND_CLEANUP=OFF \
        -DENABLE_TESTS=OFF -DENABLE_EXAMPLES=OFF -DCMAKE_INSTALL_PREFIX=/usr/local \
    && make -j3 install && cd /opt/build \
    && wget -q https://github.com/mongodb/mongo-cxx-driver/releases/download/r${MONGOCXX_VERSION}/mongo-cxx-driver-r${MONGOCXX_VERSION}.tar.gz \
    && tar xzf mongo-cxx-driver-r${MONGOCXX_VERSION}.tar.gz \
    && mkdir mongo-cxx-build && cd mongo-cxx-build \
    && cmake ../mongo-cxx-driver-r${MONGOCXX_VERSION} \
        -DCMAKE_BUILD_TYPE=Release -DBSONCXX_POLY_USE_MNMLSTC=ON \
        -DENABLE_TESTS=OFF -DCMAKE_INSTALL_PREFIX=/usr/local \
    && make -j3 install \
    && ldconfig && cd / && rm -rf /opt/build

# Catkin workspace: ros_babel_fish (source, melodic-compatible tag) + RoboTrace.
WORKDIR /ws/src
ARG BABEL_FISH_COMMIT=51be4e2ee9350a070aeb7591d8553d104aab9abb
RUN git clone -b kinetic https://github.com/StefanFabian/ros_babel_fish.git \
    && git -C ros_babel_fish checkout -q ${BABEL_FISH_COMMIT} && rm -rf ros_babel_fish/.git
# Only the packages that are built (robo_trace_ui needs RViz/a display; robo_trace_evaluation
# needs the authors' rosbags), so that editing docker/ does not invalidate the build.
COPY LICENSE /ws/src/robo_trace/
COPY robo_trace /ws/src/robo_trace/robo_trace
COPY robo_trace_msgs /ws/src/robo_trace/robo_trace_msgs
COPY robo_trace_openssl_plugin /ws/src/robo_trace/robo_trace_openssl_plugin
COPY robo_trace_ui_adaptor /ws/src/robo_trace/robo_trace_ui_adaptor
# robo_trace/package.xml has "--" inside its licence comment, which is invalid XML and
# makes catkin refuse the manifest: drop the leading "--" in the build copy only.
RUN sed -i 's/^-- \?//' /ws/src/robo_trace/robo_trace/package.xml
# Bug fixes (docker/patches): partial encryption of a non-compound field (sensor_msgs/Image.data
# in the paper's cfg_exp_a.yaml) encrypted 0 bytes and dropped the field; replaying an
# encrypted array threw "Can not assign a boolean to a non-boolean ValueMessage!"; unencrypted
# sub-messages of an encrypted message (Image.header) were flattened into the parent. Build with
# --build-arg APPLY_FIXES=0 to reproduce the upstream behaviour.
ARG APPLY_FIXES=1
COPY docker/patches /ws/patches
RUN if [ "${APPLY_FIXES}" = "1" ]; then \
        cd /ws/src/robo_trace && git apply -v /ws/patches/*.patch; \
    fi
RUN source /opt/ros/melodic/setup.bash && cd /ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF -j3

RUN useradd -m -s /bin/bash robo && chown -R robo:robo /ws
COPY docker/run_demo.bash docker/synthetic_publisher.py docker/check_recording.py /ws/demo/
COPY docker/demo_params.yaml /ws/demo/
RUN chmod +x /ws/demo/*.bash /ws/demo/*.py
WORKDIR /ws
USER robo
CMD ["/ws/demo/run_demo.bash"]
