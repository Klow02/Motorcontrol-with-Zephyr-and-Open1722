/**
 * @file can_bus.c
 * @brief Implementation of the CAN bus helper (Zephyr CAN driver).
 *
 * @see can_bus.h
 * @ingroup can_bus
 */
#include "can_bus.h"

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(can_bus, LOG_LEVEL_INF);

/**
 * @brief The CAN controller device chosen by the board as "zephyr,canbus"
 *        (on the ESP32-C6 this is twai0).
 */
static const struct device *const can_dev = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

/**
 * @brief Start the CAN controller.
 * @retval 0 on success (also if it was already started).
 * @retval -ENODEV controller not ready.
 */
int can_bus_start(void)
{
    if (!device_is_ready(can_dev)) {
        LOG_ERR("CAN-Controller nicht bereit");
        return -ENODEV;
    }
    int res = can_start(can_dev);

    /* -EALREADY just means "already started" and is not an error */
    if (res != 0 && res != -EALREADY) {
        LOG_ERR("CAN-Start fehlgeschlagen: %d", res);
        return res;
    }
    LOG_INF("CAN gestartet");
    return 0;
}

/**
 * @brief Send one 8-byte CAN frame without waiting.
 * @param[in] id    11-bit standard CAN identifier.
 * @param[in] daten 8 data bytes.
 * @return 0 on success, negative error code otherwise.
 */
int can_bus_senden(uint32_t id, const uint8_t daten[8])
{
    struct can_frame frame = {0};

    frame.id = id;          /* 11-bit standard ID */
    frame.dlc = 8;          /* 8 data bytes */
    memcpy(frame.data, daten, 8);
    /* K_NO_WAIT: never block the control loop if the TX queue is full */
    return can_send(can_dev, &frame, K_NO_WAIT, NULL, NULL);
}
