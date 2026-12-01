#ifndef PYRO_DUAL_IMU_TEST_H
#define PYRO_DUAL_IMU_TEST_H

namespace pyro
{
class ins_drv_t;
}

/**
 * @brief 双 IMU 测试：板上 BMI088 + 外接 PolarisM1。
 *
 * 两路 INS 的数据都走 USB CDC 0（frame_id 0x10/0x11），
 * PolarisM1 的配置应答以文本日志走 CDC 1（frame_id 0x20）。
 * 初始化在 pyro_init_thread 中调用；dual_imu_test_task 以 100 Hz 发送/轮询。
 */
void dual_imu_test_init();

/** @brief 100 Hz 读取两路 INS 并通过 USB CDC 0 发出；同时轮询 CDC 1 日志。 */
void dual_imu_test_task(void *argument);

/** @brief 测试里的 PolarisM1 INS；未初始化时为 nullptr。 */
pyro::ins_drv_t *dual_imu_polaris_ins();

#endif // PYRO_DUAL_IMU_TEST_H
