cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(p723_cpuapp)

# Avoid embedding host local paths into compiled binaries
zephyr_compile_options(-ffile-prefix-map=${CMAKE_CURRENT_SOURCE_DIR}=p723_cpuapp)

target_sources(app PRIVATE src/main.c)
