cmake_minimum_required(VERSION 3.10)
project(GeoNtnChannelEmulator CXX)

# GNU Radio 3.10+ requires C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)

# ==========================================================
# 1. Find all required libraries
# ==========================================================
# Find GNU Radio and its specific modules
find_package(Gnuradio "3.10" REQUIRED COMPONENTS runtime blocks zeromq channels)

# Find Boost (specifically the program_options compiled library)
find_package(Boost REQUIRED COMPONENTS program_options)

# Find yaml-cpp for parsing the satellite config
find_package(yaml-cpp REQUIRED)

# Find logging libraries used by GNU Radio under the hood
find_package(fmt REQUIRED)
find_package(spdlog REQUIRED)

# ==========================================================
# 2. Define the executable and its source files
# ==========================================================
add_executable(geo_ntn_channel_emulator 
    geo_ntn_channel_emulator.cpp 
    ntn_physics.cpp
)

# ==========================================================
# 3. Link everything together
# ==========================================================
target_link_libraries(geo_ntn_channel_emulator PRIVATE
    gnuradio::gnuradio-runtime
    gnuradio::gnuradio-blocks
    gnuradio::gnuradio-zeromq
    gnuradio::gnuradio-channels
    Boost::program_options
    yaml-cpp
    fmt::fmt
    spdlog::spdlog
)