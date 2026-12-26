/**
 * @file netzwerk.h
 * @brief WLAN connection and UDP sockets (Zephyr only).
 *
 * @details Three small helpers shared by ESP1 and ESP2:
 *  -# netzwerk_start()           connect to WLAN and set a fixed IP
 *  -# udp_empfang_oeffnen()      socket for receiving on a port
 *  -# udp_ziel() + udp_senden()  send packets to an IP/port address
 *
 * @see projekt_config.h for SSID, password, IP addresses and ports
 * @ingroup netzwerk
 */
#ifndef NETZWERK_H
#define NETZWERK_H

#include <stddef.h>
#include <stdint.h>

#include <zephyr/net/socket.h>

/** @defgroup netzwerk Network helpers
 *  @brief WLAN station setup (static IP) and non-blocking UDP helpers.
 *  @{
 */

/**
 * @brief Connect to the WLAN from projekt_config.h and set the fixed IP address.
 *
 * Blocks until the WLAN is connected (retries on failure). Also switches off
 * WLAN power saving so that packets arrive evenly, which the control loop needs.
 *
 * @param[in] meine_ip Own IPv4 address as text, e.g. IP_ESP1.
 * @retval 0       Connected and IP configured.
 * @retval -EINVAL An address in projekt_config.h is invalid.
 * @retval -EIO    The IP address could not be set.
 */
int netzwerk_start(const char *meine_ip);

/**
 * @brief Open a UDP socket that listens on @p port (all local addresses).
 * @param[in] port UDP port to listen on.
 * @return Socket descriptor (>= 0) or a negative error code.
 */
int udp_empfang_oeffnen(uint16_t port);

/**
 * @brief Open a UDP socket for sending.
 * @return Socket descriptor (>= 0) or a negative error code.
 */
int udp_sender_oeffnen(void);

/**
 * @brief Fill a destination address from an IP string and a port.
 * @param[out] ziel Address structure to fill.
 * @param[in]  ip   IPv4 address as text.
 * @param[in]  port UDP port (host byte order).
 * @retval 0       OK.
 * @retval -EINVAL @p ip is not a valid IPv4 address.
 */
int udp_ziel(struct sockaddr_in *ziel, const char *ip, uint16_t port);

/**
 * @brief Send one packet without ever blocking.
 *
 * @note If the network buffers are full the packet is simply lost (it will be
 *       replaced by the next one a few milliseconds later).
 *
 * @param[in] sock   Socket from udp_sender_oeffnen().
 * @param[in] ziel   Destination (see udp_ziel()).
 * @param[in] daten  Bytes to send.
 * @param[in] laenge Number of bytes.
 * @return Number of bytes sent, or a negative value on error.
 */
int udp_senden(int sock, const struct sockaddr_in *ziel, const uint8_t *daten, size_t laenge);

/** @} */ /* end of group netzwerk */

#endif /* NETZWERK_H */
