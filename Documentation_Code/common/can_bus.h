/**
 * @file can_bus.h
 * @brief Real CAN bus access (Zephyr only).
 *
 * @details Starts the CAN controller (the TWAI peripheral of the ESP32-C6)
 * and sends frames. Pins and bit rate are defined in the devicetree overlay
 * of each application (boards/ *.overlay). A CAN transceiver (e.g. SN65HVD230
 * or TJA1051) must be connected between the ESP and the bus.
 *
 * Both ESP1 and ESP2 use this module to publish their values on the CAN bus
 * in the same format that is also sent over WLAN (see motor_protocol.h).
 *
 * @ingroup can_bus
 */
#ifndef CAN_BUS_H
#define CAN_BUS_H

#include <stdint.h>

/** @defgroup can_bus CAN bus
 *  @brief Start the CAN controller and send 8-byte frames.
 *  @{
 */

/**
 * @brief Start the CAN controller.
 * @retval 0       Controller running (or already running).
 * @retval -ENODEV Controller device is not ready.
 * @retval other   Negative error code from the Zephyr CAN driver.
 */
int can_bus_start(void);

/**
 * @brief Send one CAN frame with 8 data bytes (11-bit standard identifier).
 *
 * @note Does not wait: if the transmit queue is full this single frame is lost.
 *
 * @param[in] id    11-bit CAN identifier (see MSG_ID_* in motor_protocol.h).
 * @param[in] daten Exactly 8 data bytes.
 * @retval 0 Frame was queued for sending.
 * @retval <0 Negative error code from the Zephyr CAN driver.
 */
int can_bus_senden(uint32_t id, const uint8_t daten[8]);

/** @} */ /* end of group can_bus */

#endif /* CAN_BUS_H */
