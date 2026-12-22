# FactorMPC: the paper's simulated obstacle-avoidance experiments (Fig. 5 and Fig. 6), headless.
#
# The factors come from this repository (GTSAMIntegration/); the closed-loop simulator is the authors'
# IPN_MPC at the commit of 16 September 2025, three weeks before the paper's preprint. No ROS, no
# flight controller and no vehicle are involved.
#
# Build:  docker build -t factormpc:demo .
# Run:    docker run --rm factormpc:demo
# Keep the logs and the figure:
#         mkdir -p out && docker run --rm --user "$(id -u):$(id -g)" -v "$PWD/out:/out" -e OUT_DIR=/out factormpc:demo
FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates curl \
      libboost-all-dev libeigen3-dev libyaml-cpp-dev \
      python3 python3-numpy python3-matplotlib \
    && rm -rf /var/lib/apt/lists/*

ARG JOBS=3

# GTSAM 4.0.3, the version named in the README
RUN mkdir -p /tmp/gtsam/build && cd /tmp/gtsam \
    && curl -fsSL https://github.com/borglab/gtsam/archive/refs/tags/4.0.3.tar.gz | tar xz --strip-components=1 \
    && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release -DGTSAM_USE_SYSTEM_EIGEN=ON \
         -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_WITH_TBB=OFF -DGTSAM_BUILD_TESTS=OFF \
         -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_TIMING_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=ON \
         -DGTSAM_BUILD_WRAP=OFF -DGTSAM_INSTALL_CYTHON_TOOLBOX=OFF \
    && make -j"${JOBS}" install && ldconfig && rm -rf /tmp/gtsam

# The authors' simulator, fetched from their repository (none of its code is included here). This commit is
# not on a branch at present; GitHub serves it by hash.
ARG IPN_COMMIT=b6a21ae7af0aadd3098d19bd579b44ca25e8c75a
RUN git init -q /opt/IPN_MPC && cd /opt/IPN_MPC \
    && git remote add origin https://github.com/RoboticsPolyu/IPN_MPC.git \
    && git config remote.origin.promisor true && git config remote.origin.partialclonefilter blob:none \
    && git fetch -q --depth 1 --filter=blob:none origin "${IPN_COMMIT}" \
    && git sparse-checkout init && git sparse-checkout set /app /config /include /src \
    && git checkout -q FETCH_HEAD \
    && rm include/UI.h \
    && sed -i 's/y_offset_ = 0.10/y_offset_ = refYOffset()/; 0,/#include/s//#include "UI.h"\n#include/' \
         include/trajectory_generator/Trajectory_generator.h \
    && sed -i -E 's/(default_random_engine meas_[a-z]+_gen);/\1(measSeed());/' app/JPCM_TGyro_CBF_Test.cpp \
    && grep -q 'refYOffset()' include/trajectory_generator/Trajectory_generator.h \
    && test "$(grep -c 'measSeed()' app/JPCM_TGyro_CBF_Test.cpp)" = 9

COPY GTSAMIntegration /opt/FactorMPC/GTSAMIntegration
COPY docker/sim /opt/FactorMPC/docker/sim
RUN cmake -S /opt/FactorMPC/docker/sim -B /opt/sim_build \
         -DIPN_DIR=/opt/IPN_MPC -DFACTORMPC_DIR=/opt/FactorMPC \
    && cmake --build /opt/sim_build -- -j"${JOBS}"

RUN useradd -m demo
USER demo
WORKDIR /home/demo
ENV MPLCONFIGDIR=/tmp/matplotlib OMP_NUM_THREADS=1 PYTHONUNBUFFERED=1
CMD ["python3", "/opt/FactorMPC/docker/sim/run_demo.py"]
