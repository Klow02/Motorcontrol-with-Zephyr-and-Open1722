/**
 * @file    main.c
 * @brief   ESP2 - controller node: computes the motor drive from setpoint and measurement.
 *
 * @details
 * Task: from the setpoint (sent by the Pi) and the measurement (sent by ESP1),
 * compute the motor drive and control the H-bridge.
 *
 * ### Data flow
 * @code
 *   Pi   --SOLLWERT (1722/WLAN)--> [ESP2] --PWM + direction--> H-bridge --> motor
 *   ESP1 --MESSWERT (1722/WLAN)--> [ESP2] --REGLER (1722/WLAN)--> Pi
 *                                         --REGLER (CAN)--------> bus
 *                                         --REGLER (1722/WLAN, 10 Hz)--> ESP1 (heartbeat)
 * @endcode
 *
 * ### Program structure (two execution contexts)
 *  - A separate thread (#empfang_thread) waits for UDP packets and stores the newest
 *    SOLLWERT and MESSWERT together with a receive timestamp.
 *  - The main loop runs the controller (common/regelung.c) every REGEL_PERIODE_MS,
 *    sets the motor and sends the REGLER status to the Pi, to CAN and (every 100 ms)
 *    to ESP1.
 *
 * Both contexts share the variables below; the mutex #daten_mutex guarantees that the
 * main loop never reads half-written values.
 *
 * ### Safety
 * If the measurement is missing for longer than @c TIMEOUT_MESSWERT_MS or the setpoint
 * for longer than @c TIMEOUT_SOLLWERT_MS, the operating mode is forced to MODE_AUS and
 * the motor is braked. (Without a measurement the controller would otherwise give full
 * power "blindly".) The REGLER message reports this with STATUS_SICHERHEIT_AKTIV.
 *
 * ### Units
 * Values travel as "centi" integers (value * 100): rpm * 100 or degrees * 100.
 * The controller itself works in rpm / degrees (floating point) and returns the drive
 * in per mille (-1000 .. +1000 = -100 % .. +100 % PWM).
 */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "avtp_link.h"
#include "can_bus.h"
#include "motor.h"
#include "motor_protocol.h"
#include "netzwerk.h"
#include "projekt_config.h"
#include "regelung.h"

LOG_MODULE_REGISTER(esp2, LOG_LEVEL_INF);

/* ------------------------------------------------------------------------
 * Shared data between the receive thread and the main loop.
 * The mutex makes sure one never reads half-written values.
 * ------------------------------------------------------------------------ */

/** @brief Protects all variables below (written by #empfang_thread, read by main()). */
static K_MUTEX_DEFINE(daten_mutex);
/** @brief Requested operating mode (MODE_AUS / MODE_DREHZAHL / MODE_WINKEL). */
static int     soll_betriebsart = MODE_AUS;
/** @brief Setpoint in rpm*100 or degrees*100, depending on #soll_betriebsart. */
static int32_t soll_centi;
/** @brief Uptime (ms) when the last setpoint arrived. */
static int64_t soll_zeit_ms;
/** @brief Actual speed from ESP1 in rpm*100 (output shaft). */
static int32_t ist_rpm_centi;
/** @brief Actual angle from ESP1 in degrees*100 (output shaft). */
static int32_t ist_winkel_centi;
/** @brief Uptime (ms) when the last measurement arrived. */
static int64_t ist_zeit_ms;

/** @brief Stack size of the receive thread in bytes. */
#define EMPFANG_STACK 4096
/** @brief Stack memory of the receive thread. */
K_THREAD_STACK_DEFINE(empfang_stack, EMPFANG_STACK);
/** @brief Thread control block of the receive thread. */
static struct k_thread empfang_thread_daten;

/**
 * @brief Receive thread: listens for SOLLWERT (port PORT_SOLLWERT) and MESSWERT (port PORT_MESSWERT).
 *
 * @details Opens one UDP socket per stream and waits with zsock_poll() (1 s timeout)
 * until a packet arrives. Each stream has its own receiver object (avtp_empfaenger_t)
 * which checks the stream ID and counts lost packets. A valid packet with the expected
 * message ID is copied into the shared variables under #daten_mutex together with the
 * current uptime. Invalid or foreign packets are ignored.
 *
 * @param a  Unused thread argument.
 * @param b  Unused thread argument.
 * @param c  Unused thread argument.
 *
 * @note Exits (and the controller then runs into the safety shutdown) if the sockets
 *       cannot be opened.
 */
static void empfang_thread(void *a, void *b, void *c)
{
    int sock_soll = udp_empfang_oeffnen(PORT_SOLLWERT);
    int sock_ist = udp_empfang_oeffnen(PORT_MESSWERT);

    if (sock_soll < 0 || sock_ist < 0) {
        LOG_ERR("UDP-Empfang konnte nicht geoeffnet werden (%d / %d)", sock_soll, sock_ist);
        return;
    }

    /* One receiver per stream: it checks the stream ID and counts gaps */
    avtp_empfaenger_t rx_soll, rx_ist;

    avtp_empfaenger_init(&rx_soll, STREAM_ID_SOLLWERT);
    avtp_empfaenger_init(&rx_ist, STREAM_ID_MESSWERT);
    LOG_INF("Empfang bereit auf Port %d (Sollwert) und %d (Messwert)", PORT_SOLLWERT, PORT_MESSWERT);

    struct zsock_pollfd fds[2] = {
        { .fd = sock_soll, .events = ZSOCK_POLLIN },
        { .fd = sock_ist,  .events = ZSOCK_POLLIN },
    };
    uint8_t puffer[128];

    for (;;) {
        /* Wait until something arrives on one of the two sockets */
        if (zsock_poll(fds, 2, 1000) <= 0) {
            continue;
        }

        for (int i = 0; i < 2; i++) {
            if (!(fds[i].revents & ZSOCK_POLLIN)) {
                continue;
            }
            int n = (int)zsock_recv(fds[i].fd, puffer, sizeof(puffer), 0);
            uint32_t id;
            uint8_t daten[8];

            if (n <= 0) {
                continue;
            }

            k_mutex_lock(&daten_mutex, K_FOREVER);
            if (i == 0 && avtp_paket_lesen(&rx_soll, puffer, n, &id, daten) &&
                id == MSG_ID_SOLLWERT) {
                soll_betriebsart = daten[0];
                soll_centi = get_i32(&daten[1]);
                soll_zeit_ms = k_uptime_get();
            } else if (i == 1 && avtp_paket_lesen(&rx_ist, puffer, n, &id, daten) &&
                       id == MSG_ID_MESSWERT) {
                ist_rpm_centi = get_i32(&daten[0]);
                ist_winkel_centi = get_i32(&daten[4]);
                ist_zeit_ms = k_uptime_get();
            }
            k_mutex_unlock(&daten_mutex);
        }
    }
}

/**
 * @brief Program entry: starts motor, CAN, WLAN and the receive thread, then runs the control loop.
 *
 * @details Control loop (every @c REGEL_PERIODE_MS):
 *  -# Copy the shared values under the mutex and check the timeouts.
 *  -# Safety: if setpoint or measurement is too old -> mode forced to MODE_AUS.
 *  -# Run the controller (regelung_schritt()) with setpoint/measurement converted from
 *     centi to rpm / degrees; round the result to int16 per mille.
 *  -# Apply it with motor_setzen().
 *  -# Send the REGLER status: CAN every round, Pi every @c PI_TEILER-th round,
 *     ESP1 (heartbeat) every 100 ms.
 *  -# Once per second print a log line (including the reason of a safety shutdown).
 *
 * The loop uses a fixed time grid with absolute wake-up times. If it runs late
 * (e.g. WLAN was busy), it re-aligns and sleeps at least 1 ms so the network threads
 * get CPU time. The measured time step @c dt_s is passed to the controller.
 *
 * @retval -1 The motor pins/PWM are not ready; nothing is done in that case.
 * @note The function normally never returns.
 */
int main(void)
{
    LOG_INF("ESP2 Regler-Knoten startet");

    if (motor_start() != 0) {
        return -1;                   /* motor pins not ready -> do nothing */
    }
    can_bus_start();
    netzwerk_start(IP_ESP2);         /* waits until WLAN is connected */

    /* Start the receiving in its own thread */
    k_thread_create(&empfang_thread_daten, empfang_stack, EMPFANG_STACK, empfang_thread,
                    NULL, NULL, NULL, 5, 0, K_NO_WAIT);

    /* Sender for the REGLER status to the Pi */
    int sock = udp_sender_oeffnen();
    struct sockaddr_in ziel_pi;
    avtp_sender_t tx;

    udp_ziel(&ziel_pi, IP_PI, PORT_REGLER);
    avtp_sender_init(&tx, STREAM_ID_REGLER);

    /* Heartbeat to ESP1: the same REGLER message, but only 10 times per second.
     * ESP1 only sends its measurements at full rate once it hears this
     * (otherwise it would flood the WLAN with "where is ESP2?" requests). */
    struct sockaddr_in ziel_esp1;
    avtp_sender_t tx_esp1;

    udp_ziel(&ziel_esp1, IP_ESP1, PORT_HALLO);
    avtp_sender_init(&tx_esp1, STREAM_ID_REGLER);
    int hallo = 0;                   /* counts loop rounds up to 100 ms */

    struct regelung regler;          /* state of the controllers (integrators, ramp, ...) */

    regelung_init(&regler);

    int64_t naechster_takt = k_uptime_get();   /* absolute time (ms) of the next round */
    int64_t letzte_zeit = naechster_takt;      /* time of the previous round, for dt */
    int teiler = 0;                  /* send the status to the Pi only every PI_TEILER-th round */
    int ausgabe = 0;                 /* counts rounds up to 1 s for the log line */

    for (;;) {
        /* Fixed 10 ms time grid */
        naechster_takt += REGEL_PERIODE_MS;
        if (naechster_takt <= k_uptime_get()) {
            /* We are late (e.g. WLAN slowed us down). Do not catch up in a burst,
             * but re-align and sleep at least 1 ms so that the network threads
             * also get CPU time. */
            naechster_takt = k_uptime_get() + 1;
        }
        k_sleep(K_TIMEOUT_ABS_MS(naechster_takt));

        int64_t jetzt = k_uptime_get();
        float dt_s = (float)(jetzt - letzte_zeit) / 1000.0f;

        letzte_zeit = jetzt;

        /* 1) Fetch the current values (copy under the mutex) */
        k_mutex_lock(&daten_mutex, K_FOREVER);
        int     betriebsart = soll_betriebsart;
        int32_t soll = soll_centi;
        int32_t rpm = ist_rpm_centi;
        int32_t winkel = ist_winkel_centi;
        bool    soll_alt = (jetzt - soll_zeit_ms) > TIMEOUT_SOLLWERT_MS;
        bool    ist_alt = (jetzt - ist_zeit_ms) > TIMEOUT_MESSWERT_MS;

        k_mutex_unlock(&daten_mutex);

        /* 2) Safety: missing data -> motor off */
        bool sicherheit = soll_alt || ist_alt;

        if (sicherheit) {
            betriebsart = MODE_AUS;
        }

        /* 3) Run the controller (internally in rpm and degrees, hence /100) */
        float promille = regelung_schritt(&regler, betriebsart, (float)soll / 100.0f,
                                          (float)rpm / 100.0f, (float)winkel / 100.0f, dt_s);
        int16_t ausgang = (int16_t)(promille >= 0 ? promille + 0.5f : promille - 0.5f);

        /* 4) Drive the motor */
        motor_setzen(ausgang);

        /* 5) Send the REGLER status: CAN (every round), Pi (every PI_TEILER-th) */
        float aktiver_soll = regelung_aktiver_soll(&regler, (float)soll / 100.0f);
        int32_t aktiver_soll_centi = (int32_t)(aktiver_soll * 100.0f + (aktiver_soll >= 0 ? 0.5f : -0.5f));
        uint8_t daten[8] = {0};

        daten[0] = (uint8_t)betriebsart;
        put_i32(&daten[1], aktiver_soll_centi);
        put_i16(&daten[5], ausgang);
        daten[7] = sicherheit ? STATUS_SICHERHEIT_AKTIV : 0;

        can_bus_senden(MSG_ID_REGLER, daten);

        if (++teiler >= PI_TEILER) {
            teiler = 0;
            uint8_t paket[AVTP_PAKET_LAENGE];
            size_t laenge = avtp_paket_bauen(&tx, MSG_ID_REGLER, daten, paket);

            udp_senden(sock, &ziel_pi, paket, laenge);
        }

        if (++hallo >= 100 / REGEL_PERIODE_MS) {      /* every 100 ms */
            hallo = 0;
            uint8_t paket[AVTP_PAKET_LAENGE];
            size_t laenge = avtp_paket_bauen(&tx_esp1, MSG_ID_REGLER, daten, paket);

            udp_senden(sock, &ziel_esp1, paket, laenge);
        }

        if (++ausgabe >= 1000 / REGEL_PERIODE_MS) {
            ausgabe = 0;
            LOG_INF("Modus %d, Soll %d, Ist %d U/min, Ausgang %d Promille%s%s%s", betriebsart,
                (int)(aktiver_soll_centi / 100), (int)(rpm / 100), ausgang,
                sicherheit ? "  [SICHERHEIT]" : "",
                soll_alt ? "  (Sollwert vom Pi fehlt)" : "",     /* nothing arriving from the Pi? */
                ist_alt ? "  (Messwert von ESP1 fehlt)" : "");   /* nothing arriving from ESP1? */
        }
    }
    return 0;
}
