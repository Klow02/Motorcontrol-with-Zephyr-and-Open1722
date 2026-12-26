/**
 * @file avtp_link.h
 * @brief Thin wrapper around Open1722: packs one CAN frame into an IEEE 1722 packet and back.
 *
 * @details
 * These files wrap ONE CAN frame (CAN identifier + 8 data bytes) into an
 * IEEE 1722 packet on the sending side and unwrap it again on the receiving
 * side. They contain NO network functions (no sockets) - only the packet
 * format. Because of that they can also be compiled and tested on a PC
 * (see tests/test_avtp.c).
 *
 * ### Packet layout
 * All multi-byte fields are "big endian" (network byte order). The packet is
 * 32 bytes long and is sent as the payload of a UDP datagram:
 *
 * | Bytes   | Part            | Content                                                        |
 * |---------|-----------------|----------------------------------------------------------------|
 * | 0..3    | UDP encapsulation | 32-bit packet counter (IEEE 1722 "UDP encapsulation")        |
 * | 4..15   | NTSCF header    | type 0x82, version, data length, 8-bit counter, 64-bit Stream-ID |
 * | 16..23  | ACF-CAN-Brief   | message type, length, 29-bit CAN identifier                    |
 * | 24..31  | Payload         | the 8 CAN data bytes                                           |
 *
 * NTSCF = "Non-Time-Synchronous Control Format", ACF = "AVTP Control Format".
 *
 * All functions named `Avtp_Ntscf_...`, `Avtp_CanBrief_...`, `Avtp_Udp_...`
 * come from the Open1722 library; this module only calls them in the right order.
 *
 * @see motor_protocol.h for the meaning of the 8 data bytes
 * @see projekt_config.h for stream IDs and UDP ports
 */
#ifndef AVTP_LINK_H
#define AVTP_LINK_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/** @defgroup avtp_link IEEE 1722 packet building / parsing
 *  @brief Build and read the 32-byte ACF-CAN-Brief-in-NTSCF-in-UDP packets.
 *  @{
 */

/** Total packet length in bytes: 4 (UDP encapsulation) + 12 (NTSCF) + 8 + 8 (ACF header + CAN data). */
#define AVTP_PAKET_LAENGE 32   /* 4 (UDP-Encap.) + 12 (NTSCF) + 8 + 8 (ACF) */

/**
 * @brief State of one sender (one stream).
 *
 * Every talker owns a stream identified by a 64-bit Stream-ID and numbers its
 * packets so that receivers can detect lost packets.
 */
typedef struct {
    uint64_t stream_id;   /**< 64-bit IEEE 1722 Stream-ID written into every packet. */
    uint32_t zaehler;     /**< Number of the NEXT packet to send (increments per packet). */
} avtp_sender_t;

/**
 * @brief State of one receiver (listens to exactly one stream).
 */
typedef struct {
    uint64_t stream_id;           /**< Only packets of this stream are accepted. */
    uint32_t erwarteter_zaehler;  /**< Counter value the next packet should carry. */
    uint32_t luecken;             /**< How many times a packet was missing (diagnostics). */
    bool     erstes_paket;        /**< true until the first valid packet arrived (no gap check before). */
} avtp_empfaenger_t;

/**
 * @brief Initialise a sender.
 * @param[out] s         Sender state to initialise.
 * @param[in]  stream_id 64-bit Stream-ID of the stream this sender talks on.
 */
void avtp_sender_init(avtp_sender_t *s, uint64_t stream_id);

/**
 * @brief Initialise a receiver.
 * @param[out] e         Receiver state to initialise.
 * @param[in]  stream_id Only packets with this Stream-ID will be accepted.
 */
void avtp_empfaenger_init(avtp_empfaenger_t *e, uint64_t stream_id);

/**
 * @brief Build one IEEE 1722 packet containing a CAN frame.
 *
 * @param[in,out] s      Sender state (its counter is incremented).
 * @param[in]     can_id CAN identifier (the project uses 11-bit IDs, see motor_protocol.h).
 * @param[in]     daten  Exactly 8 CAN data bytes.
 * @param[out]    puffer Output buffer, at least ::AVTP_PAKET_LAENGE bytes large.
 * @return Length of the packet in bytes (= ::AVTP_PAKET_LAENGE).
 */
size_t avtp_paket_bauen(avtp_sender_t *s, uint32_t can_id,
                        const uint8_t daten[8], uint8_t *puffer);

/**
 * @brief Read a received packet.
 *
 * Returns true only if the packet is valid AND belongs to the expected
 * stream; then CAN ID and data are available. Anything else (damaged, wrong
 * stream, wrong type, wrong version) is discarded.
 *
 * @param[in,out] e      Receiver state (gap counter and expected counter are updated).
 * @param[in]     puffer Received UDP payload.
 * @param[in]     laenge Number of valid bytes in @p puffer.
 * @param[out]    can_id Receives the CAN identifier.
 * @param[out]    daten  Receives the 8 CAN data bytes (zero padded).
 * @retval true  Packet accepted; @p can_id and @p daten are valid.
 * @retval false Packet rejected; outputs must not be used.
 */
bool avtp_paket_lesen(avtp_empfaenger_t *e, const uint8_t *puffer, size_t laenge,
                      uint32_t *can_id, uint8_t daten[8]);

/** @} */ /* end of group avtp_link */

#endif /* AVTP_LINK_H */
