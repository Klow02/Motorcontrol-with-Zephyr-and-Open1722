/**
 * @file motor_protocol.h
 * @brief Layout of the four messages exchanged between Pi, ESP1 and ESP2.
 *
 * @details
 * All messages are "CAN frames": one identifier and 8 data bytes.
 *
 * The trick: Open1722 can pack CAN frames directly into IEEE 1722 packets
 * (ACF-CAN). Therefore the SAME format is used for WLAN (IEEE 1722) and for
 * the real CAN bus - ESP1 and ESP2 only have to assemble a message once and
 * can send it over both paths.
 *
 * ### Number format
 * Multi-byte values are stored "little endian" (lowest byte first).
 * "centi" means value x 100, so 1234 = 12.34.
 *  - Speed in 1/100 rpm   (e.g. 150000 = 1500.00 rpm)
 *  - Angle in 1/100 degree (e.g. 36000 = 360.00 deg = one revolution)
 *
 * The angle keeps counting across several revolutions (36000, 72000, ...)
 * and is 0 when ESP1 is switched on.
 *
 * @note The IEEE 1722 headers themselves are big endian; only the 8 CAN data
 *       bytes defined here are little endian.
 *
 * @see avtp_link.h for the packet container, projekt_config.h for stream IDs/ports
 * @ingroup protocol
 */
#ifndef MOTOR_PROTOCOL_H
#define MOTOR_PROTOCOL_H

#include <stdint.h>

/** @defgroup protocol Message protocol
 *  @brief Message IDs, operating modes, payload layouts and byte helpers.
 *  @{
 */

/** @name Message IDs (CAN identifiers)
 *  @{ */
#define MSG_ID_SOLLWERT  0x100  /**< Pi   -> ESP2  (setpoint; WLAN/1722 only)                */
#define MSG_ID_MESSWERT  0x101  /**< ESP1 -> ESP2, Pi (WLAN) and CAN bus (measured values)   */
#define MSG_ID_REGLER    0x102  /**< ESP2 -> Pi (WLAN) and CAN bus (controller status)       */
#define MSG_ID_MOTORDREHZAHL 0x103 /**< ESP1 -> Pi (WLAN) and CAN bus: motor speed + gear ratio */
/** @} */

/** @name Operating modes
 *  @{ */
#define MODE_AUS        0       /**< Motor off (de-energised / brake).          */
#define MODE_DREHZAHL   1       /**< Setpoint is a speed (rpm).                 */
#define MODE_WINKEL     2       /**< Setpoint is an angle (degrees).            */
/** @} */

/**
 * @page protocol_layout Payload layouts
 *
 * ### SOLLWERT (0x100), Pi -> ESP2
 * | Byte | Content |
 * |------|---------|
 * | 0    | operating mode (MODE_...) |
 * | 1..4 | setpoint, int32 centi (rpm*100 or degrees*100) |
 * | 5..7 | unused (0) |
 *
 * ### MESSWERT (0x101), ESP1 -> ESP2 / Pi / CAN
 * | Byte | Content |
 * |------|---------|
 * | 0..3 | measured speed, int32 centi (rpm*100, negative = reverse) |
 * | 4..7 | measured angle, int32 centi (degrees*100) |
 *
 * ### MOTORDREHZAHL (0x103), ESP1 -> Pi / CAN (display only, the controller does not need it)
 * | Byte | Content |
 * |------|---------|
 * | 0..3 | speed of the MOTOR shaft (before the gearbox), int32 centi (rpm*100) |
 * | 4..7 | gear ratio, int32 in 1/1000 (30:1 -> 30000, no gearbox -> 1000) |
 *
 * Important: MESSWERT (0x101) holds speed and angle of the OUTPUT shaft
 * (after the gearbox; without a gearbox that is the motor shaft). The
 * setpoint refers to this shaft as well.
 *
 * ### REGLER (0x102), ESP2 -> Pi / CAN
 * | Byte | Content |
 * |------|---------|
 * | 0    | active operating mode |
 * | 1..4 | "controlled setpoint", int32 centi: the setpoint the controller really follows (for speed: after the ramp, see esp2 main.c) |
 * | 5..6 | motor drive, int16 in per mille (-1000..+1000 = +-100 %) |
 * | 7    | status bits: bit 0 = 1 -> safety shutdown active (measurement or setpoint missing) |
 */

/** Status bit (REGLER byte 7, bit 0): safety shutdown is active (measured value or setpoint is missing). */
#define STATUS_SICHERHEIT_AKTIV  0x01

/** @name Helper functions to write/read bytes (little endian)
 *  @{ */

/**
 * @brief Write a 32-bit signed integer little endian.
 * @param[out] p Destination, at least 4 bytes.
 * @param[in]  v Value to write.
 */
static inline void put_i32(uint8_t *p, int32_t v)
{
    uint32_t u = (uint32_t)v;
    p[0] = (uint8_t)(u);
    p[1] = (uint8_t)(u >> 8);
    p[2] = (uint8_t)(u >> 16);
    p[3] = (uint8_t)(u >> 24);
}

/**
 * @brief Read a little endian 32-bit signed integer.
 * @param[in] p Source, at least 4 bytes.
 * @return The decoded value.
 */
static inline int32_t get_i32(const uint8_t *p)
{
    uint32_t u = (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
                 ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
    return (int32_t)u;
}

/**
 * @brief Write a 16-bit signed integer little endian.
 * @param[out] p Destination, at least 2 bytes.
 * @param[in]  v Value to write.
 */
static inline void put_i16(uint8_t *p, int16_t v)
{
    uint16_t u = (uint16_t)v;
    p[0] = (uint8_t)(u);
    p[1] = (uint8_t)(u >> 8);
}

/**
 * @brief Read a little endian 16-bit signed integer.
 * @param[in] p Source, at least 2 bytes.
 * @return The decoded value.
 */
static inline int16_t get_i16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
/** @} */

/** @} */ /* end of group protocol */

#endif /* MOTOR_PROTOCOL_H */
