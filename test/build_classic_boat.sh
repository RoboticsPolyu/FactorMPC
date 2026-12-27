#!/bin/bash
# Build only the official PX4 v1.16 Gazebo Classic boat's plugin dependencies.
set -euo pipefail
base="$HOME/ipn_sitl/gazebo-classic"
prefix="$HOME/ipn_sitl/gz11"
px4="$HOME/ipn_sitl/px4/build/px4_sitl_default"
commit=70683dc759cbd3ebccfa78429b564f8b1fb5d149
mkdir -p "$base"/{src,plugins}
cd "$base"
if ! test -f classic.tgz; then
    curl -fL "https://codeload.github.com/PX4/PX4-SITL_gazebo-classic/tar.gz/$commit" -o classic.tgz
fi
echo '6c331da9f594d27a33ee52eaa2213477b3303932cb2624f86cd0f8948b3051c7  classic.tgz' | sha256sum -c -
if ! test -f src/worlds/boat.world; then
    tar -xzf classic.tgz --strip-components=1 -C src
fi
export PATH="$prefix/bin:$PATH" PKG_CONFIG_PATH="$prefix/lib/pkgconfig"
export LD_LIBRARY_PATH="$prefix/lib"
cd plugins
msgs="$prefix/include/gazebo-11/gazebo/msgs"
test -f Imu.pb.cc || protoc -I../src/msgs -I"$msgs/proto" --cpp_out=. ../src/msgs/*.proto
# Boost 1.90 renamed the asynchronous I/O service. Adapt the build copies only.
cp ../src/include/mavlink_interface.h .
cp ../src/include/gazebo_mavlink_interface.h .
sed -i 's/boost::asio::io_service /boost::asio::io_context /' mavlink_interface.h
sed 's/io_service_\.post(/boost::asio::post(io_service_, /g' ../src/src/mavlink_interface.cpp > mavlink_interface.cpp
cat > Makefile <<'MAKE'
CXXFLAGS := $(shell pkg-config --cflags gazebo) -std=c++17 -fPIC -pthread -w -I. -I../src/include -I$(PREFIX)/include/eigen3 -I$(MSGS) -I$(PX4)/mavlink -include boost/bind.hpp
LIBS := -L. -L$(PREFIX)/lib -Wl,-rpath,$(PREFIX)/lib -Wl,-rpath,$(CURDIR) $(shell pkg-config --libs gazebo) -ltinyxml -lprotobuf
VPATH = ../src/src
plugins = gazebo_imu_plugin gazebo_gps_plugin gazebo_barometer_plugin gazebo_magnetometer_plugin gazebo_motor_model gazebo_mavlink_interface gazebo_usv_dynamics_plugin
all: $(plugins:%=lib%.so)
libmessages.so: $(patsubst %.cc,%.o,$(wildcard *.pb.cc))
	$(CXX) -shared -o $@ $^ $(LIBS)
libgazebo_mavlink_interface.so: mavlink_interface.o
libgazebo_magnetometer_plugin.so: geo_mag_declination.o
lib%.so: %.o libmessages.so
	$(CXX) -shared -o $@ $^ $(LIBS)
.SECONDARY:
MAKE
make -j"${JOBS:-2}" PREFIX="$prefix" MSGS="$msgs" PX4="$px4"
