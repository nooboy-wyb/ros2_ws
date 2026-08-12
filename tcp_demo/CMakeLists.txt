cmake_minimum_required(VERSION 3.10)
project(tcp_demo CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(tcp_server src/server.cpp)
target_link_libraries(tcp_server pthread)

add_executable(tcp_client src/client.cpp)
target_link_libraries(tcp_client pthread)
