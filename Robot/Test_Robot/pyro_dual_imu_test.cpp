#include "pyro_dual_imu_test.h"

#include "BMI088_driver.h"
#include "BMI088_middleware.h"
#include "pyro_bsp_spi.h"
#include "pyro_bsp_uart.h"
#include "pyro_bsp_can.h"
#include "pyro_ins_drv.h"
#include "pyro_polaris_m1_drv.h"
#include "pyro_polaris_m1_uart.h"
#include "pyro_polaris_m1_can.h"
#include "pyro_usb_cdc_drv.h"

#include "FreeRTOS.h"
#include "task.h"

#include <cstdio>

namespace
{
using namespace pyro;

constexpr uint8_t USB_PORT_DATA        = 0U; // 两路 IMU 数据都走 CDC0
constexpr uint8_t USB_PORT_CONFIG_LOG  = 1U; // 配置应答日志走 CDC1
constexpr uint8_t USB_FRAME_ID_BMI     = 0x10U;
constexpr uint8_t USB_FRAME_ID_POLARIS = 0x11U;
constexpr uint8_t USB_FRAME_ID_LOG     = 0x20U;
constexpr uint32_t SEND_PERIOD_MS      = 1U; // 100 Hz

/**
 * @brief USB CDC 0 上的固定 12 B 载荷：yaw / pitch / roll（rad）。
 *
 * 两路数据用 frame_id 区分：0x10 = BMI088，0x11 = PolarisM1。
 * 线上为小端；Python 端用 "<3f" 解。姿态无效时不发送这一帧。
 */
struct attitude_payload_t
{
    float yaw;
    float pitch;
    float roll;
};

static_assert(sizeof(attitude_payload_t) == 12U,
              "attitude payload must be 12 bytes");

ins_drv_t *g_onboard_ins = nullptr;
ins_drv_t *g_polaris_ins = nullptr;

void send_one(ins_drv_t *ins, const uint8_t frame_id)
{
    if (ins == nullptr)
        return;

    float yaw = 0.0f, pitch = 0.0f, roll = 0.0f;
    if (ins->get_rads_n(&yaw, &pitch, &roll) != PYRO_OK)
        return; // 被动模式下没有 request 时，这里会直接跳过

    const attitude_payload_t payload{yaw, pitch, roll};
    (void)usb_cdc_drv_t::instance().send(
        USB_PORT_DATA, frame_id,
        reinterpret_cast<const uint8_t *>(&payload),
        static_cast<uint16_t>(sizeof(payload)));
}

const char *response_name(const uint8_t code)
{
    switch (code)
    {
    case 0x81U:
        return "MODE";
    case 0x82U:
        return "DIRECTION";
    case 0x83U:
        return "BAD_MASK";
    default:
        return "UNKNOWN";
    }
}

void send_config_logs()
{
    if (g_polaris_ins == nullptr)
        return;

    imu_config_response_t response{};
    while (g_polaris_ins->poll_config_response(response))
    {
        char text[128];
        const int len = std::snprintf(
            text, sizeof(text),
            "Polaris cfg resp %s code=0x%02X data=%02X %02X %02X %02X "
            "%02X %02X %02X %02X tick=%lu\r\n",
            response_name(response.code), static_cast<unsigned>(response.code),
            static_cast<unsigned>(response.payload[0]),
            static_cast<unsigned>(response.payload[1]),
            static_cast<unsigned>(response.payload[2]),
            static_cast<unsigned>(response.payload[3]),
            static_cast<unsigned>(response.payload[4]),
            static_cast<unsigned>(response.payload[5]),
            static_cast<unsigned>(response.payload[6]),
            static_cast<unsigned>(response.payload[7]),
            static_cast<unsigned long>(response.tick));
        if (len > 0)
        {
            const uint16_t send_len =
                (len < static_cast<int>(sizeof(text)))
                    ? static_cast<uint16_t>(len)
                    : static_cast<uint16_t>(sizeof(text) - 1U);
            (void)usb_cdc_drv_t::instance().send(
                USB_PORT_CONFIG_LOG, USB_FRAME_ID_LOG,
                reinterpret_cast<const uint8_t *>(text), send_len);
        }
    }
}
} // namespace

void dual_imu_test_init()
{
    using namespace pyro;

    (void)usb_cdc_drv_t::instance().init("PYRO-DUAL-IMU");

    /* ---------------- 板上 BMI088（SPI2） ---------------- */
    static bmi088_spi_t device(
        bsp_spi::get_spi2(),
        {CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin},
        {CS1_GYRO_GPIO_Port, CS1_GYRO_Pin});
    static bmi088_drv_t bmi(device);

    imu_raw_data_t &raw = bmi.read_imu_data();
    raw.cfg.calibrate_flag = false;
    raw.cali.gx_offset     = 0.0f;
    raw.cali.gy_offset     = 0.0f;
    raw.cali.gz_offset     = 0.0f;
    raw.cali.g_norm        = 9.80665f;

    static ins_drv_t onboard_ins("ins_onboard");
    ins_config_t onboard_cfg;
    onboard_cfg.direct   = ins_config_t::imu_direct_t::DIRECT_1;
    onboard_cfg.g_norm   = raw.cali.g_norm;
    onboard_cfg.stale_ms = 50U; // BMI088 的 ODR 低于 1 kHz，留余量
    (void)onboard_ins.init(bmi, onboard_cfg);
    g_onboard_ins = &onboard_ins;

    /* ---------------- 外接 PolarisM1（UART7） ---------------- */
    static polaris_m1_uart_t polaris_link(bsp_uart::get_uart7());
    static polaris_m1_can_t polaris_can(bsp_can::get_can3(), 1);
    polaris_m1_config_t polaris_cfg;
    polaris_cfg.direct      = 1U;
    polaris_cfg.rate_hz     = 1000U;
    polaris_cfg.passive     = false;
    polaris_cfg.active_mask = 0x07;
    polaris_cfg.send_config = true;
    static polaris_m1_drv_t polaris(polaris_can, polaris_cfg);

    static ins_drv_t polaris_ins("ins_polaris");
    ins_config_t polaris_ins_cfg;
    polaris_ins_cfg.g_norm       = 9.80665f;
    polaris_ins_cfg.zero_heading = false;
    polaris_ins_cfg.stale_ms     = 50U;
    (void)polaris_ins.init(polaris, polaris_ins_cfg);
    g_polaris_ins = &polaris_ins;
}

pyro::ins_drv_t *dual_imu_polaris_ins()
{
    return g_polaris_ins;
}

void dual_imu_test_task(void *argument)
{
    (void)argument;

    int i = 0;
    bool flag = false;

    TickType_t wake = xTaskGetTickCount();
    while (true) {
        // if (i == 1000) {
        //     if (flag)
        //         g_polaris_ins->set_passive(true);
        //     else
        //         g_polaris_ins->set_passive(false);
        //     flag = !flag;
        //     i = 0;
        // }
        // i++;
        // if (!flag)
        //     g_polaris_ins->request(0x07);
        send_one(g_onboard_ins, USB_FRAME_ID_BMI);
        send_one(g_polaris_ins, USB_FRAME_ID_POLARIS);
        send_config_logs();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(SEND_PERIOD_MS));
    }
}
