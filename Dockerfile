FROM nvidia/cuda:11.8.0-devel-ubuntu22.04

CMD ["/bin/bash"]

# Args for setting up non-root users, example command to use your own user:
# docker build -t <name: vtr3> \
#   --build-arg USERID=$(id -u) \
#   --build-arg GROUPID=$(id -g) \
#   --build-arg USERNAME=$(whoami) \
#   --build-arg HOMEDIR=${HOME} \
#   --build-arg CUDA_ARCH=$(nvidia-smi --query-gpu=compute_cap --format=csv,noheader | head -n1) .
#
# CUDA_ARCH lists the GPU architectures OpenCV's CUDA kernels are compiled for.
# The default covers Turing (7.5), Ampere (8.0, 8.6) and Ada (8.9) so the
# published image runs on any of them; CUDA_ARCH_PTX also embeds PTX that newer
# GPUs JIT-compile on first use. For a faster local build, pass only your GPU's
# compute capability as shown above.
ARG GROUPID=0
ARG USERID=0
ARG USERNAME=root
ARG HOMEDIR=/root
ARG CUDA_ARCH="7.5;8.0;8.6;8.9"
ARG CUDA_ARCH_PTX="8.9"
ARG OPENCV_VERSION=4.10.0

RUN if [ ${GROUPID} -ne 0 ]; then addgroup --gid ${GROUPID} ${USERNAME}; fi \
  && if [ ${USERID} -ne 0 ]; then adduser --disabled-password --gecos '' --uid ${USERID} --gid ${GROUPID} ${USERNAME}; fi

# Default number of threads for make build
ARG NUMPROC=12

ENV DEBIAN_FRONTEND=noninteractive

## Switch to specified user to create directories
USER ${USERID}:${GROUPID}

ENV VTRROOT=${HOMEDIR}/ASRL/vtr3
ENV VTRSRC=${VTRROOT}/src \
  VTRDATA=${VTRROOT}/data \
  VTRTEMP=${VTRROOT}/temp \
  VTRMODELS=${VTRROOT}/models \
  GRIZZLY=${VTRROOT}/grizzly \
  WARTHOG=${VTRROOT}/warthog \
  HUNTER=${VTRROOT}/hunter

ENV VTRUI=${VTRSRC}/main/src/vtr_gui/vtr_gui/vtr-gui
ENV MAKEFLAGS="-j2"

RUN echo "alias build_ui='npm --prefix ${VTRUI} install ${VTRUI}; npm --prefix ${VTRUI} run build'" >> ~/.bashrc
RUN echo "alias build_vtr='source /opt/ros/humble/setup.bash; cd ${VTRSRC}/main; colcon build --symlink-install'" >> ~/.bashrc

## Switch to root to install dependencies
USER 0:0

## Base system dependencies
# Every apt RUN removes /var/lib/apt/lists in the same layer so the package
# index is not baked into the image.
RUN apt-get update && apt-get upgrade -q -y \
  && apt-get install -q -y \
    build-essential cmake git pkg-config lsb-release curl wget gnupg2 unzip \
    nano vim htop tmux gosu \
    libc6-dbg gdb valgrind \
    libboost-all-dev libomp-dev libeigen3-dev \
    libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev freeglut3-dev \
    python3 python3-dev python3-distutils python3-pip python3-numpy \
    libsqlite3-dev sqlite3 libtiff-dev libcurl4-openssl-dev \
    libbotan-2-dev \
  && rm -rf /var/lib/apt/lists/*

## Build OpenCV + contrib with CUDA (needed by vtr_vision: cudafeatures2d,
## cudastereo, xfeatures2d). This sits early in the file so edits to later
## layers do not trigger a rebuild. Installed to /usr/local/opencv_cuda.
# Only the modules VTR uses are built; tests, perf tests and apps are skipped.
# Python bindings are not built: python code uses the apt cv2 from ROS.
RUN apt-get update && apt-get install -q -y \
    libgtk2.0-dev libavcodec-dev libavformat-dev libswscale-dev \
    libtbb-dev libjpeg-dev libpng-dev libwebp-dev \
  && rm -rf /var/lib/apt/lists/*

RUN mkdir -p /tmp/opencv_build && cd /tmp/opencv_build \
  && git clone --depth 1 --branch ${OPENCV_VERSION} https://github.com/opencv/opencv.git \
  && git clone --depth 1 --branch ${OPENCV_VERSION} https://github.com/opencv/opencv_contrib.git \
  && mkdir -p opencv/build && cd opencv/build \
  && cmake \
    -D CMAKE_BUILD_TYPE=RELEASE \
    -D CMAKE_INSTALL_PREFIX=/usr/local/opencv_cuda \
    -D OPENCV_EXTRA_MODULES_PATH=/tmp/opencv_build/opencv_contrib/modules \
    -D BUILD_LIST=core,imgproc,imgcodecs,videoio,highgui,features2d,flann,calib3d,xfeatures2d,plot,cudev,cudaarithm,cudafilters,cudawarping,cudaimgproc,cudafeatures2d,cudastereo \
    -D BUILD_TESTS=OFF \
    -D BUILD_PERF_TESTS=OFF \
    -D BUILD_EXAMPLES=OFF \
    -D BUILD_opencv_apps=OFF \
    -D BUILD_DOCS=OFF \
    -D BUILD_JAVA=OFF \
    -D BUILD_opencv_python2=OFF \
    -D BUILD_opencv_python3=OFF \
    -D WITH_CUDA=ON \
    -D CUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda-11.8 \
    -D CUDA_ARCH_BIN="${CUDA_ARCH}" \
    -D CUDA_ARCH_PTX="${CUDA_ARCH_PTX}" \
    -D BUILD_opencv_cudacodec=OFF \
    -D WITH_TBB=ON \
    -D WITH_OPENMP=ON \
    -D WITH_GTK=ON \
    -D WITH_FFMPEG=ON \
    -D WITH_VTK=OFF \
    -D OPENCV_GENERATE_PKGCONFIG=ON \
    .. \
  && make -j${NUMPROC} && make install \
  && cd / && rm -rf /tmp/opencv_build

ENV LD_LIBRARY_PATH=/usr/local/opencv_cuda/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}

## Install PROJ (8.2.0) (this is for graph_map_server in vtr_navigation)
RUN git clone --depth 1 --branch 8.2.0 https://github.com/OSGeo/PROJ.git /tmp/proj \
  && mkdir -p /tmp/proj/build && cd /tmp/proj/build \
  && cmake -DBUILD_TESTING=OFF .. && cmake --build . -j${NUMPROC} --target install \
  && cd / && rm -rf /tmp/proj
ENV LD_LIBRARY_PATH=/usr/local/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}


## Install ROS2
# UTF-8
RUN apt-get update && apt-get install -q -y locales \
  && locale-gen en_US en_US.UTF-8 \
  && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
  && rm -rf /var/lib/apt/lists/*
ENV LANG=en_US.UTF-8
# Add ROS2 key and install from Debian packages, plus VTR specific ROS2 dependencies
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key  -o /usr/share/keyrings/ros-archive-keyring.gpg \
  && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null \
  && apt-get update && apt-get install -q -y \
    ros-humble-desktop \
    ros-humble-xacro \
    ros-humble-vision-msgs \
    ros-humble-vision-opencv \
    ros-humble-perception-pcl ros-humble-pcl-ros \
    ros-humble-rmw-cyclonedds-cpp \
    ros-humble-rmw-zenoh-cpp \
    ros-humble-rosbag2-storage-mcap \
    ros-humble-tf2-tools \
  && rm -rf /var/lib/apt/lists/*

## Install misc dependencies
RUN apt-get update && apt-get install -q -y \
    protobuf-compiler \
    libpcl-dev \
    libcanberra-gtk-module libcanberra-gtk3-module \
    libbluetooth-dev libcwiid-dev \
    python3-colcon-common-extensions \
    virtualenv \
    clang-format \
  && rm -rf /var/lib/apt/lists/*

## Install Node more recent version
RUN curl -fsSL https://deb.nodesource.com/setup_25.x -o /tmp/nodesource_setup.sh \
  && bash /tmp/nodesource_setup.sh \
  && apt-get install -q -y nodejs \
  && rm -rf /tmp/nodesource_setup.sh /var/lib/apt/lists/*

## Install python dependencies
RUN pip3 install --no-cache-dir \
  tmuxp \
  pyyaml \
  pyproj \
  scipy \
  zmq \
  flask \
  flask_socketio \
  eventlet \
  python-socketio \
  python-socketio[client] \
  websocket-client

RUN mkdir -p ${HOMEDIR}/.matplotcpp && cd ${HOMEDIR}/.matplotcpp \
  && git clone https://github.com/lava/matplotlib-cpp.git . \
  && mkdir -p ${HOMEDIR}/.matplotcpp/build && cd ${HOMEDIR}/.matplotcpp/build \
  && cmake .. && cmake --build . -j${NUMPROC} --target install


##Install LibTorch (download, unpack and delete the zip in one layer)
RUN curl -fL https://download.pytorch.org/libtorch/cu118/libtorch-cxx11-abi-shared-with-deps-2.0.0%2Bcu118.zip --output /tmp/libtorch.zip \
  && unzip -q /tmp/libtorch.zip -d /opt/torch \
  && rm /tmp/libtorch.zip
ENV TORCH_LIB=/opt/torch/libtorch
ENV LD_LIBRARY_PATH=$TORCH_LIB/lib${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}
ENV CMAKE_PREFIX_PATH=$TORCH_LIB${CMAKE_PREFIX_PATH:+:${CMAKE_PREFIX_PATH}}

RUN apt-get update && apt-get install -q -y swig liblapack-dev libmetis-dev \
  && rm -rf /var/lib/apt/lists/*
## Install casadi (C++ library and python module) to /usr/local/casadi.
# Built from source because the pip wheel uses the pre-C++11 string ABI, which
# cannot link with ROS or libtorch. casadi >= 3.7 defines its std::ostream
# operators in namespace casadi instead of std; the old utiasASRL/casadi fork
# existed only to remove the std::pair one, which clashed with libtorch.
ARG CASADI_VERSION=3.8.2
RUN git clone --depth 1 --branch ${CASADI_VERSION} https://github.com/casadi/casadi.git /tmp/casadi \
  && mkdir -p /tmp/casadi/build && cd /tmp/casadi/build \
  && cmake -DWITH_PYTHON=ON -DWITH_PYTHON3=ON -DWITH_IPOPT=ON -DWITH_BUILD_IPOPT=ON -DWITH_BUILD_REQUIRED=ON -DWITH_SELFCONTAINED=ON .. \
  && make -j${NUMPROC} install \
  && cd / && rm -rf /tmp/casadi
ENV PYTHONPATH=${PYTHONPATH:+${PYTHONPATH}:}/usr/local
ENV LD_LIBRARY_PATH=/usr/local/casadi:${LD_LIBRARY_PATH}


ENV NVIDIA_DRIVER_CAPABILITIES=compute,utility,graphics

COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]

## Switch to specified user
USER ${USERID}:${GROUPID}
