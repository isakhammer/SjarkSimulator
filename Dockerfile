FROM ros:humble AS builder

RUN apt-get update && \
    apt-get -y install git cmake build-essential wget file qtbase5-dev libqt5svg5-dev \
                       ros-humble-rviz2 libqtav-dev \
                       libqt5websockets5-dev libqt5opengl5-dev libqt5x11extras5-dev \
                       libprotoc-dev libzmq3-dev liblz4-dev libzstd-dev libmosquittopp-dev \
                       python3-pip python3-dev python3-venv python3-numpy python3-pytest \
                       gfortran libblas-dev liblapack-dev libopenblas-dev

ENV ACADOS_SOURCE_DIR=/opt/acados
ENV LD_LIBRARY_PATH=/opt/acados/lib:$LD_LIBRARY_PATH
ENV PATH=/opt/acados/bin:$PATH
ENV PYTHONPATH=/usr/local/lib/python3.10/dist-packages:$PYTHONPATH

RUN git clone --recursive --depth 1 --branch v0.5.3 https://github.com/acados/acados.git /opt/acados && \
    mkdir -p /opt/acados/build && \
    cd /opt/acados/build && \
    cmake -DCMAKE_INSTALL_PREFIX=/opt/acados .. && \
    make -j"$(nproc)" && \
    make install

RUN mkdir -p /opt/acados/bin && \
    wget -qO /opt/acados/bin/t_renderer https://github.com/acados/tera_renderer/releases/download/v0.2.0/t_renderer-v0.2.0-linux-amd64 && \
    chmod +x /opt/acados/bin/t_renderer

RUN python3 -m pip install --no-cache-dir --upgrade pip && \
    python3 -m pip install --no-cache-dir casadi && \
    python3 -m pip install --no-cache-dir -e /opt/acados/interfaces/acados_template


WORKDIR /opt/ws_plotjuggler/src
RUN git clone https://github.com/PlotJuggler/plotjuggler_msgs.git
RUN git clone https://github.com/facontidavide/PlotJuggler.git
RUN git clone https://github.com/PlotJuggler/plotjuggler-ros-plugins.git

WORKDIR /opt/ws_plotjuggler
RUN rosdep update && rosdep install -y --from-paths src --ignore-src


SHELL ["/bin/bash", "-c"]
RUN source /opt/ros/humble/setup.bash && colcon build

RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc
RUN echo "source /opt/ws_plotjuggler/install/setup.sh" >> /root/.bashrc
RUN echo "source /root/code/common_scripts.sh" >> /root/.bashrc
WORKDIR /root/code
COPY . .




CMD ["bash"]
