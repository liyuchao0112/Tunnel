/**
 * @file pyro_init_thread.cpp
 * @brief TEST_ROBOT 的板级初始化：DWT、双 IMU（BMI088 + PolarisM1）与 USB CDC。
 */
#include "FreeRTOS.h"
#include "pyro_bsp_can.h"
#include "pyro_bsp_uart.h"
#include "task.h"

#include "pyro_dwt_drv.h"
#include "pyro_dual_imu_test.h"
namespace pyro
{

extern "C" void pyro_init_thread(void *argument)
{
    (void)argument;

    pyro::dwt_drv_t::init(480);

    // vTaskDelay(100);

    pyro::bsp_uart::get_uart7().reset(921600, UART_WORDLENGTH_8B, UART_STOPBITS_1,
                    UART_PARITY_NONE);
    pyro::bsp_uart::get_uart7().enable_rx_dma();

    bsp_can::init_all();

    dual_imu_test_init();       // BMI088 + PolarisM1 + USB CDC 0/1

    xTaskCreate(dual_imu_test_task, "dual_imu_test", 1024, nullptr,
                configMAX_PRIORITIES - 3, nullptr);

    vTaskDelete(nullptr);
}

}
