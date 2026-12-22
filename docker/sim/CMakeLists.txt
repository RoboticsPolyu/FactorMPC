# Headless build of the authors' simulator (IPN_MPC, app/JPCM_TGyro_CBF_Test.cpp).
#   cbf_sim_factormpc : simulator + the factors of this repository (GTSAMIntegration/)
#   cbf_sim_ipn       : simulator + its own copy of the factors
#   check_jacobians   : analytic against numerical derivatives of this repository's factors
cmake_minimum_required(VERSION 3.10)
project(factormpc_sim CXX)

set(IPN_DIR "" CACHE PATH "IPN_MPC checkout")
set(FACTORMPC_DIR "" CACHE PATH "FactorMPC checkout")
set(OVERLAY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/overlay")

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
# Same flags as the upstream CMakeLists.txt
set(CMAKE_CXX_FLAGS "-std=c++14 -fpermissive -w")
set(CMAKE_CXX_FLAGS_RELEASE "-DNDEBUG -O2")

find_package(Eigen3 REQUIRED NO_MODULE)
find_package(GTSAM 4.0.3 REQUIRED)
find_package(yaml-cpp REQUIRED)

set(SIM_SOURCES
  ${IPN_DIR}/app/JPCM_TGyro_CBF_Test.cpp
  ${IPN_DIR}/src/dynamics/Quadrotor_SO3.cpp
  ${IPN_DIR}/src/env_sensors_sim/Landmarks.cpp
  ${IPN_DIR}/src/env_sensors_sim/Lidar.cpp
  ${IPN_DIR}/src/trajectory_generator/Trajectory_generator.cpp)
set(LIBS gtsam_unstable gtsam yaml-cpp)

add_executable(cbf_sim_factormpc ${SIM_SOURCES}
  ${FACTORMPC_DIR}/GTSAMIntegration/CBF_factor.cpp
  ${FACTORMPC_DIR}/GTSAMIntegration/factors.cpp)
target_include_directories(cbf_sim_factormpc BEFORE PRIVATE
  ${OVERLAY_DIR} ${OVERLAY_DIR}/ui ${FACTORMPC_DIR} ${FACTORMPC_DIR}/GTSAMIntegration ${IPN_DIR}/include)
target_link_libraries(cbf_sim_factormpc ${LIBS})

# A shared library, as upstream: two factors are defined in both CBF_factor.h and CBF_factor.cpp, which a
# single static link rejects.
add_library(ipn_factors SHARED
  ${IPN_DIR}/src/control/CBF_factor.cpp
  ${IPN_DIR}/src/control/Dynamics_factor.cpp
  ${IPN_DIR}/src/control/Dynamics_control_factor.cpp)
target_include_directories(ipn_factors PRIVATE ${IPN_DIR}/include)
target_link_libraries(ipn_factors ${LIBS})

add_executable(cbf_sim_ipn ${SIM_SOURCES})
target_include_directories(cbf_sim_ipn BEFORE PRIVATE ${OVERLAY_DIR}/ui ${IPN_DIR}/include)
target_link_libraries(cbf_sim_ipn ipn_factors ${LIBS})

add_executable(check_jacobians check_jacobians.cpp
  ${FACTORMPC_DIR}/GTSAMIntegration/CBF_factor.cpp
  ${FACTORMPC_DIR}/GTSAMIntegration/factors.cpp)
target_include_directories(check_jacobians PRIVATE ${FACTORMPC_DIR}/GTSAMIntegration)
target_link_libraries(check_jacobians ${LIBS})
