/**
 * @file netzwerk.c
 * @brief Implementation of the WLAN / UDP helpers.
 *
 * @details netzwerk_start() performs these steps:
 *  -# register a callback that logs all WLAN events (to see WHY a connection fails),
 *  -# scan for networks (diagnostics: our SSID must show up in the list),
 *  -# connect with SSID/password from projekt_config.h (retry until it works),
 *  -# switch off WLAN power saving,
 *  -# set a static IPv4 address, netmask and gateway.
 *
 * @see netzwerk.h
 * @ingroup netzwerk
 */
#include "netzwerk.h"

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/net_if.h>
#include <zephyr/net/net_mgmt.h>
#include <zephyr/net/wifi_mgmt.h>

#include "projekt_config.h"

LOG_MODULE_REGISTER(netzwerk, LOG_LEVEL_INF);

/** Semaphore given by the WLAN event "connect result" (wakes up netzwerk_start()). */
static K_SEM_DEFINE(wlan_ergebnis, 0, 1);
/** Result of the last connection attempt (0 = connected, otherwise an error/status code). */
static int wlan_status;
/** Callback registration object for the WLAN management events. */
static struct net_mgmt_event_callback wifi_callback;

/**
 * @brief WLAN event handler: logs everything the WLAN stack reports.
 *
 * Handles scan results, scan end, connect result (gives the semaphore) and
 * disconnect (logs the reason code).
 *
 * @param[in] cb       Callback object; cb->info points to the event data.
 * @param[in] ereignis Event type (NET_EVENT_WIFI_...).
 * @param[in] iface    Network interface that produced the event (unused).
 */
static void wifi_ereignis(struct net_mgmt_event_callback *cb, uint64_t ereignis,
                          struct net_if *iface)
{
    if (ereignis == NET_EVENT_WIFI_SCAN_RESULT) {
        /* One network found in the surroundings */
        const struct wifi_scan_result *e = cb->info;

        LOG_INF("  gefunden: '%s'  Kanal %u  Signal %d dBm  Sicherheit %s", e->ssid, e->channel,
                e->rssi, wifi_security_txt(e->security));
    } else if (ereignis == NET_EVENT_WIFI_SCAN_DONE) {
        LOG_INF("  Suche beendet");
    } else if (ereignis == NET_EVENT_WIFI_CONNECT_RESULT) {
        const struct wifi_status *status = cb->info;

        wlan_status = status->status;   /* 0 = connected */
        LOG_INF("Verbindungsergebnis: %d (0 = ok)", wlan_status);
        k_sem_give(&wlan_ergebnis);
    } else if (ereignis == NET_EVENT_WIFI_DISCONNECT_RESULT) {
        const struct wifi_status *status = cb->info;

        LOG_WRN("Verbindung getrennt, Grund %d", status->disconn_reason);
    }
}

/**
 * @brief Connect to WLAN and configure the static IP (see netzwerk.h).
 *
 * @note Blocks (retrying every ~3 s) until the access point accepted the
 *       connection. A first attempt right after reset may fail with reason
 *       208 ("association comeback too long"); the next attempt normally works.
 *
 * @param[in] meine_ip Own IPv4 address as text.
 * @retval 0       Success.
 * @retval -EINVAL Invalid address text in projekt_config.h.
 * @retval -EIO    IP address could not be set.
 */
int netzwerk_start(const char *meine_ip)
{
    struct net_if *iface = net_if_get_default();

    net_mgmt_init_event_callback(&wifi_callback, wifi_ereignis,
                                 NET_EVENT_WIFI_CONNECT_RESULT | NET_EVENT_WIFI_DISCONNECT_RESULT |
                                 NET_EVENT_WIFI_SCAN_RESULT | NET_EVENT_WIFI_SCAN_DONE);
    net_mgmt_add_event_callback(&wifi_callback);

    /* Diagnostics: which networks does the ESP see? Our SSID has to show up here. */
    struct wifi_scan_params suche = {0};

    LOG_INF("Suche WLANs ...");
    if (net_mgmt(NET_REQUEST_WIFI_SCAN, iface, &suche, sizeof(suche)) != 0) {
        LOG_WRN("WLAN-Suche konnte nicht gestartet werden");
    }
    k_sleep(K_SECONDS(5));

    /* Credentials from projekt_config.h */
    struct wifi_connect_req_params wlan = {0};

    wlan.ssid = (const uint8_t *)WIFI_SSID;
    wlan.ssid_length = sizeof(WIFI_SSID) - 1;
    wlan.psk = (const uint8_t *)WIFI_PASSWORT;
    wlan.psk_length = sizeof(WIFI_PASSWORT) - 1;
    wlan.security = WIFI_SECURITY_TYPE_PSK;
    wlan.band = WIFI_FREQ_BAND_2_4_GHZ;
    wlan.channel = WIFI_CHANNEL_ANY;
    wlan.mfp = WIFI_MFP_OPTIONAL;

    /* Connect - on failure try again after 3 s */
    for (;;) {
        LOG_INF("Verbinde mit WLAN '%s' ...", WIFI_SSID);
        k_sem_reset(&wlan_ergebnis);
        int res = net_mgmt(NET_REQUEST_WIFI_CONNECT, iface, &wlan, sizeof(wlan));

        if (res == 0 && k_sem_take(&wlan_ergebnis, K_SECONDS(20)) == 0 && wlan_status == 0) {
            break;
        }
        LOG_WRN("WLAN nicht verbunden (Fehler %d / Status %d), neuer Versuch", res, wlan_status);
        k_sleep(K_SECONDS(3));
    }
    LOG_INF("WLAN verbunden");

     /* Switch off WLAN power saving: in power-save mode the radio sleeps between
     * the beacons of the access point, so packets arrive delayed and in bursts.
     * A control loop needs evenly spaced packets. */
    struct wifi_ps_params ps = {.enabled = WIFI_PS_DISABLED};

    if (net_mgmt(NET_REQUEST_WIFI_PS, iface, &ps, sizeof(ps)) != 0) {
        LOG_WRN("Stromsparmodus konnte nicht ausgeschaltet werden");
    } else {
        LOG_INF("WLAN-Stromsparmodus aus");
    }

    /* Set static IP address, netmask and gateway */
    LOG_INF("Setze IP-Adresse %s ...", meine_ip);   /* diagnostics: shows whether it hangs here */
    struct in_addr adresse, maske, gateway;

    if (net_addr_pton(AF_INET, meine_ip, &adresse) || net_addr_pton(AF_INET, IP_NETMASK, &maske) ||
        net_addr_pton(AF_INET, IP_GATEWAY, &gateway)) {
        LOG_ERR("Ungueltige IP-Adresse in projekt_config.h");
        return -EINVAL;
    }
    if (net_if_ipv4_addr_add(iface, &adresse, NET_ADDR_MANUAL, 0) == NULL) {
        LOG_ERR("IP-Adresse konnte nicht gesetzt werden");
        return -EIO;
    }
    net_if_ipv4_set_netmask_by_addr(iface, &adresse, &maske);
    net_if_ipv4_set_gw(iface, &gateway);
    LOG_INF("IP-Adresse: %s", meine_ip);
    return 0;
}

/**
 * @brief Open a UDP socket bound to @p port on all local addresses.
 * @param[in] port UDP port to listen on.
 * @return Socket descriptor or negative errno value.
 */
int udp_empfang_oeffnen(uint16_t port)
{
    int sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

    if (sock < 0) {
        return -errno;
    }

    struct sockaddr_in adresse = {0};

    adresse.sin_family = AF_INET;
    adresse.sin_port = htons(port);
    adresse.sin_addr.s_addr = htonl(INADDR_ANY);   /* listen on all addresses */

    if (zsock_bind(sock, (struct sockaddr *)&adresse, sizeof(adresse)) < 0) {
        int fehler = -errno;

        zsock_close(sock);
        return fehler;
    }
    return sock;
}

/**
 * @brief Open an unbound UDP socket used only for sending.
 * @return Socket descriptor or negative errno value.
 */
int udp_sender_oeffnen(void)
{
    int sock = zsock_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);

    return sock < 0 ? -errno : sock;
}

/**
 * @brief Fill a sockaddr_in from an IP string and a port.
 * @param[out] ziel Address to fill.
 * @param[in]  ip   IPv4 address text.
 * @param[in]  port UDP port.
 * @retval 0       Success.
 * @retval -EINVAL Invalid IP text.
 */
int udp_ziel(struct sockaddr_in *ziel, const char *ip, uint16_t port)
{
    memset(ziel, 0, sizeof(*ziel));
    ziel->sin_family = AF_INET;
    ziel->sin_port = htons(port);
    return zsock_inet_pton(AF_INET, ip, &ziel->sin_addr) == 1 ? 0 : -EINVAL;
}

/**
 * @brief Send a datagram without blocking.
 * @param[in] sock   Sending socket.
 * @param[in] ziel   Destination address.
 * @param[in] daten  Data to send.
 * @param[in] laenge Number of bytes.
 * @return Bytes sent or a negative value on error.
 */
int udp_senden(int sock, const struct sockaddr_in *ziel, const uint8_t *daten, size_t laenge)
{
    /* ZSOCK_MSG_DONTWAIT = never wait. If the network buffers are full right now,
     * only this one packet is lost (the next one follows 5-10 ms later), but the
     * control loop does not hang and does not block the network threads. */
    return (int)zsock_sendto(sock, daten, laenge, ZSOCK_MSG_DONTWAIT, (const struct sockaddr *)ziel,
                             sizeof(*ziel));
}
