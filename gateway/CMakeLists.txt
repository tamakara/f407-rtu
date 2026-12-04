cmake_minimum_required(VERSION 3.16)
project(f407_gateway C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

add_executable(f407_gateway
    src/main.c
    src/mb_tcp_client.c
    src/store_sqlite.c
    src/mqtt_bridge.c
    src/gw_core.c
)

target_include_directories(f407_gateway PRIVATE src)

target_compile_definitions(f407_gateway PRIVATE _POSIX_C_SOURCE=200809L)
target_compile_options(f407_gateway PRIVATE -Wall -Wextra -Wpedantic -O2 -g)

target_link_libraries(f407_gateway PRIVATE
    pthread
    sqlite3
    paho-mqtt3c
)
