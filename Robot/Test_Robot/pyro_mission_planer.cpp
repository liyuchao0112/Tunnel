/**
 * @file pyro_mission_planer.cpp
 * @brief TEST_ROBOT 的启动入口，覆盖 CubeMX 中的 weak 定义。
 */
#include "FreeRTOS.h"
#include "task.h"

extern "C"
{
    extern void pyro_init_thread(void *argument);

    void start_mission_planer_task(void const *argument)
    {
        xTaskCreate(pyro_init_thread, "pyro_init_thread", 512, nullptr,
                    configMAX_PRIORITIES - 1, nullptr);

        vTaskDelete(nullptr);
    }
}
