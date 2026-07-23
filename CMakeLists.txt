cmake_minimum_required(VERSION 3.13)
project(vics_decoder)

file(GLOB_RECURSE SRC "src/*.cpp")

# SDR++ が提供するモジュール共通 CMake を読み込む。
# in-tree ビルド (SDRPlusPlus のツリー内に配置) では SDRPP_MODULE_CMAKE が
# 親スコープで定義されている。
include(${SDRPP_MODULE_CMAKE})

target_include_directories(vics_decoder PRIVATE "src/")
