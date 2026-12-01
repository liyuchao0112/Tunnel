# =========================================================================
# TEST_ROBOT：IMU / INS 接入测试目标
# 通过 -DROBOT_ID=0 选择；只做最少的板级初始化，便于单独验证新 IMU。
# =========================================================================
add_library(Test_Robot OBJECT)

target_sources(Test_Robot PRIVATE
    pyro_mission_planer.cpp
    pyro_init_thread.cpp
    pyro_dual_imu_test.cpp
)

target_include_directories(Test_Robot PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_link_libraries(Test_Robot PUBLIC
    stm32cubemx
    dsppp_lib
    PYRo
)
