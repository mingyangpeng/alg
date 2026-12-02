# P3 门面：SICK C API 与版本/生命周期入口的实现（extern "C"，对外稳定面）。
# 本文件只登记源文件路径，不改 G2 已完成的 C 化接口与 PRIVATE 链接口径。
set(FACADE_SOURCES
    ${CMAKE_CURRENT_LIST_DIR}/Point3DAlg_SickIO.cpp
    ${CMAKE_CURRENT_LIST_DIR}/HeightMapAdapter.cpp
)
