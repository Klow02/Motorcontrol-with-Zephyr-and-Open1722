/**
 * @file    main.c
 * @brief   ESP1 - encoder node: reads the motor's Hall encoder and reports speed and angle.
 *
 * @details
 * ESP1 measures how the motor shaft moves and distributes the result to everybody who
 * needs it. It does NOT control anything; the control loop runs on ESP2.
 *
 * ### Data flow
 * @code
 *   Hall encoder (A/B) --> [ESP1] --IEEE 1722 / WLAN--> ESP2 (every measurement, 100 Hz)
 *                                 --IEEE 1722 / WLAN--> Pi   (every PI_TEILER-th measurement)
 *                                 --CAN bus------------> bus (every measurement)
 * @endcode
 * Messages sent (formats: see motor_protocol.h):
 *  - @c MSG_ID_MESSWERT      : speed and angle of the gearbox OUTPUT shaft (ESP2, Pi, CAN)
 *  - @c MSG_ID_MOTORDREHZAHL : speed of the MOTOR shaft and the gear ratio (Pi, CAN; display only)
 *
 * ### How it works
 *  -# Every edge of channel A or B raises an interrupt. From the pin state before and
 *     after the edge, enc_isr() decides whether the shaft moved one step forward or
 *     backward and counts a counter up or down ("quadrature decoding").
 *  -# Every MESS_PERIODE_MS (10 ms nominal) the main loop reads the counter and computes
 *     @code
 *       angle [deg]  = counter * 360 / ENCODER_COUNTS_PER_REV
 *       speed [rpm]  = counter change over the last RPM_FENSTER samples -> rpm
 *     @endcode
 *     These values are valid for the shaft the encoder sits on; they are then converted
 *     to the motor shaft and to the gearbox output shaft with FAKTOR_MOTOR and
 *     FAKTOR_AUSGANG (see projekt_config.h).
 *  -# The results are sent as MESSWERT / MOTORDREHZAHL messages.
 *
 * ### Heartbeat towards ESP2
 * ESP2 sends a short "I am here" message (PORT_HALLO) every 100 ms. As long as ESP1
 * has not heard it for one second, it only sends 1 packet per second ("knocking").
 * Sending at full rate to an unreachable address would produce a flood of ARP
 * requests and bring the WLAN to a halt.
 *
 * @note Units: speed in rpm, angle in degrees; on the wire both are sent as
 *       "centi" values (value * 100) in little-endian int32.
 */
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <stdlib.h>

#include "avtp_link.h"
#include "can_bus.h"
#include "motor_protocol.h"
#include "netzwerk.h"
#include "projekt_config.h"

LOG_MODULE_REGISTER(esp1, LOG_LEVEL_INF);

/**
 * @brief Number of measurements the speed calculation looks back (5 x 10 ms = 50 ms).
 *
 * Larger = smoother value but slower to react; smaller = faster but more "jittery".
 */
#define RPM_FENSTER 5

/* ------------------------------------------------------------------------
 * Encoder pins: defined in the overlay (boards/ *.overlay) in the node "zephyr,user"
 * ------------------------------------------------------------------------ */

/** @brief Devicetree node that holds the user-defined pins ("zephyr,user" in the overlay). */
#define BENUTZER DT_PATH(zephyr_user)

/** @brief GPIO of encoder channel A (property @c encoder-a-gpios in the overlay). */
static const struct gpio_dt_spec enc_a = GPIO_DT_SPEC_GET(BENUTZER, encoder_a_gpios);
/** @brief GPIO of encoder channel B (property @c encoder-b-gpios in the overlay). */
static const struct gpio_dt_spec enc_b = GPIO_DT_SPEC_GET(BENUTZER, encoder_b_gpios);

/** @brief Zephyr GPIO callback object that links the pin interrupt to enc_isr(). */
static struct gpio_callback enc_callback;
/**
 * @brief Current counter value in encoder steps (signed, counts up forward, down backward).
 *
 * Written from the interrupt with atomic_add(), read from the main loop with
 * atomic_get(), so no lock is needed.
 */
static atomic_t enc_zaehler;
/** @brief Last seen state of the two pins: bit 1 = channel A, bit 0 = channel B. */
static uint8_t  enc_zustand;

/**
 * @brief Lookup table for quadrature steps.
 *
 * Index = (old_state << 2) | new_state, with state = (A << 1) | B.
 * Forward, the sequence runs 00 -> 01 -> 11 -> 10 -> 00 (+1 each),
 * backward in the opposite order (-1 each).
 * Entries with 0: no change, or an invalid jump (e.g. a glitch where both
 * channels seem to change at once).
 */
static const int8_t SCHRITT[16] = {
    /* alt 00 */  0, +1, -1,  0,
    /* alt 01 */ -1,  0,  0, +1,
    /* alt 10 */ +1,  0,  0, -1,
    /* alt 11 */  0, -1, +1,  0,
};

/**
 * @brief Interrupt handler: called on EVERY edge of channel A or B. Must be short!
 *
 * @details Reads both pins, looks up the step (+1, -1 or 0) in #SCHRITT using the
 * previous and the new state, remembers the new state and adds the step (multiplied
 * by @c ENCODER_RICHTUNG, which allows reversing the counting direction) to
 * #enc_zaehler.
 *
 * @param port  GPIO controller that raised the interrupt (unused).
 * @param cb    Callback object (unused).
 * @param pins  Bit mask of the pins that triggered (unused; both pins are re-read).
 *
 * @note Runs in interrupt context. Only atomic operations are used on shared data.
 */
static void enc_isr(const struct device *port, struct gpio_callback *cb, uint32_t pins)
{
    uint8_t neu = (uint8_t)((gpio_pin_get_dt(&enc_a) ? 2 : 0) | (gpio_pin_get_dt(&enc_b) ? 1 : 0));
    int8_t schritt = SCHRITT[(enc_zustand << 2) | neu];

    enc_zustand = neu;
    if (schritt != 0) {
        atomic_add(&enc_zaehler, ENCODER_RICHTUNG * schritt);
    }
}

/**
 * @brief Configures the two encoder pins and enables the edge interrupts.
 *
 * @details Both pins become inputs (the pull-up comes from the overlay flags), the
 * start state is stored, and the callback #enc_callback is registered for both pins
 * with interrupts on rising AND falling edges.
 *
 * @retval 0       Success.
 * @retval -ENODEV A GPIO controller is not ready (check the overlay).
 */
static int encoder_start(void)
{
    if (!gpio_is_ready_dt(&enc_a) || !gpio_is_ready_dt(&enc_b)) {
        return -ENODEV;
    }
    /* Both pins as input (pull-up comes from the overlay) */
    gpio_pin_configure_dt(&enc_a, GPIO_INPUT);
    gpio_pin_configure_dt(&enc_b, GPIO_INPUT);

    /* Remember the start state, then enable interrupts on both edges */
    enc_zustand = (uint8_t)((gpio_pin_get_dt(&enc_a) ? 2 : 0) | (gpio_pin_get_dt(&enc_b) ? 1 : 0));
    gpio_init_callback(&enc_callback, enc_isr, BIT(enc_a.pin) | BIT(enc_b.pin));
    gpio_add_callback(enc_a.port, &enc_callback);   /* A and B are on the same port */
    gpio_pin_interrupt_configure_dt(&enc_a, GPIO_INT_EDGE_BOTH);
    gpio_pin_interrupt_configure_dt(&enc_b, GPIO_INT_EDGE_BOTH);
    return 0;
}

/**
 * @brief Converts a float to int32 with rounding to nearest (without the math library).
 *
 * @param x  Value to convert.
 * @return   @p x rounded half away from zero.
 */
static int32_t runden(float x)
{
    return (int32_t)(x >= 0.0f ? x + 0.5f : x - 0.5f);
}

/**
 * @brief Program entry: starts encoder, CAN and WLAN, then runs the measurement loop forever.
 *
 * @details Loop steps (every @c MESS_PERIODE_MS):
 *  -# Read the counter and the time.
 *  -# Angle in degrees from the counter.
 *  -# Speed in rpm from the counter change over the last #RPM_FENSTER samples
 *     (ring buffer @c hist_zaehler / @c hist_zeit_ms).
 *  -# Convert to motor shaft and output shaft (@c FAKTOR_MOTOR / @c FAKTOR_AUSGANG).
 *  -# Pack MESSWERT (output shaft) and MOTORDREHZAHL (motor shaft) messages.
 *  -# Send: CAN always; ESP2 at full rate if it is alive (else 1 packet/s);
 *     the Pi every @c PI_TEILER-th round.
 *  -# Once per second print a log line.
 *
 * The loop uses a fixed time grid (absolute wake-up times, so no drift). If it is
 * running late (e.g. because the WLAN stack was busy) it does not try to catch up in
 * a burst but re-aligns itself and sleeps at least 1 ms so the network threads get CPU time.
 *
 * @retval -1 The encoder pins are not available (only returned on startup error).
 * @note The function normally never returns.
 */
int main(void)
{
    LOG_INF("ESP1 Encoder-Knoten startet");

    if (encoder_start() != 0) {
        LOG_ERR("Encoder-Pins nicht bereit - Overlay pruefen");
        return -1;
    }
    can_bus_start();                 /* CAN laeuft auch, falls es spaeter ausfaellt nur Log */
    netzwerk_start(IP_ESP1);         /* waits until WLAN is connected */

    /* Destination addresses and senders for the two WLAN receivers.
     * Each receiver gets its own packet counter so that it can detect losses
     * correctly (the Pi only receives every 5th packet). */
    int sock = udp_sender_oeffnen();
    struct sockaddr_in ziel_esp2, ziel_pi;

    udp_ziel(&ziel_esp2, IP_ESP2, PORT_MESSWERT);
    udp_ziel(&ziel_pi, IP_PI, PORT_MESSWERT);
    avtp_sender_t tx_esp2, tx_pi;

    avtp_sender_init(&tx_esp2, STREAM_ID_MESSWERT);
    avtp_sender_init(&tx_pi, STREAM_ID_MESSWERT);

    /* Heartbeat from ESP2 (arrives 10 times per second on PORT_HALLO).
     * As long as ESP2 does not report, we only send it 1 packet per second
     * (knocking). Sending at full rate to an unreachable address produces
     * many ARP requests and cripples the WLAN. */
    int sock_hallo = udp_empfang_oeffnen(PORT_HALLO);
    int64_t esp2_zeit_ms = -100000;      /* time of the last heartbeat (ms since boot) */
    int anklopfen = 0;                   /* counts rounds between "knocking" packets */

    /* History of the last counter values for the speed calculation */
    int32_t hist_zaehler[RPM_FENSTER];   /* counter values of the last RPM_FENSTER samples */
    int64_t hist_zeit_ms[RPM_FENSTER];   /* matching timestamps in ms */
    int32_t start = (int32_t)atomic_get(&enc_zaehler);
    int64_t jetzt = k_uptime_get();

    for (int i = 0; i < RPM_FENSTER; i++) {
        hist_zaehler[i] = start;
        hist_zeit_ms[i] = jetzt;
    }

    int64_t naechster_takt = jetzt;      /* absolute time (ms) of the next loop round */
    int teiler = 0;          /* counts up to PI_TEILER */
    int ausgabe = 0;         /* for the log output once per second */
    int slot = 0;            /* current position in the history ring buffer */

    for (;;) {
        /* Wait for the next 10 ms tick (fixed time grid, no drifting) */
        naechster_takt += MESS_PERIODE_MS;
        if (naechster_takt <= k_uptime_get()) {
            /* We are late (e.g. WLAN slowed us down). Do not catch up in a burst,
             * but re-align and sleep at least 1 ms so that the network threads
             * also get CPU time. */
            naechster_takt = k_uptime_get() + 1;
        }
        k_sleep(K_TIMEOUT_ABS_MS(naechster_takt));

        /* 1) Read the counter */
        int32_t zaehler = (int32_t)atomic_get(&enc_zaehler);
        int64_t zeit_ms = k_uptime_get();

        /* 2) Angle in degrees: counter * 360 / steps per revolution */
        float winkel = (float)zaehler * 360.0f / (float)ENCODER_COUNTS_PER_REV;

        /* 3) Speed in rpm from the change relative to the oldest entry in the
         *    history (= RPM_FENSTER measurements ago) */
        int32_t d_zaehler = zaehler - hist_zaehler[slot];
        int64_t d_zeit_ms = zeit_ms - hist_zeit_ms[slot];
        float drehzahl = 0.0f;

        if (d_zeit_ms > 0) {
            /* revolutions = d_zaehler / steps_per_rev;  rpm = revolutions / time_in_minutes */
            drehzahl = (float)d_zaehler * 60000.0f /
                       ((float)ENCODER_COUNTS_PER_REV * (float)d_zeit_ms);
        }
        hist_zaehler[slot] = zaehler;       /* store the new value in place of the oldest */
        hist_zeit_ms[slot] = zeit_ms;
        slot = (slot + 1) % RPM_FENSTER;

            /* 3b) Convert to the right shafts: 'drehzahl'/'winkel' are valid for
         *    the shaft the encoder sits on, the FAKTOR_ values convert them. */
        float drehzahl_motor = drehzahl * FAKTOR_MOTOR;       /* before the gearbox */
        float drehzahl_ausgang = drehzahl * FAKTOR_AUSGANG;   /* after the gearbox */
        float winkel_ausgang = winkel * FAKTOR_AUSGANG;

        /* 4) MESSWERT: speed and angle of the OUTPUT shaft (ESP2 controls on these) */
        uint8_t daten[8];
        int32_t drehzahl_centi = runden(drehzahl_ausgang * 100.0f);
        int32_t winkel_centi = runden(winkel_ausgang * 100.0f);

        put_i32(&daten[0], drehzahl_centi);
        put_i32(&daten[4], winkel_centi);

        /* 4b) MOTORDREHZAHL (display only): motor shaft + gear ratio x1000 */
        uint8_t daten_motor[8];
        put_i32(&daten_motor[0], runden(drehzahl_motor * 100.0f));
        put_i32(&daten_motor[4], runden(UEBERSETZUNG * 1000.0f));

        /* 5) Send: CAN bus, ESP2 (always), Pi (every PI_TEILER-th time) */
        can_bus_senden(MSG_ID_MESSWERT, daten);
        can_bus_senden(MSG_ID_MOTORDREHZAHL, daten_motor);

        uint8_t paket[AVTP_PAKET_LAENGE];
        size_t laenge = avtp_paket_bauen(&tx_esp2, MSG_ID_MESSWERT, daten, paket);

        /* Pick up heartbeats from ESP2 (without waiting) */
        uint8_t hallo_puffer[128];

        while (sock_hallo >= 0 &&
               zsock_recv(sock_hallo, hallo_puffer, sizeof(hallo_puffer), ZSOCK_MSG_DONTWAIT) > 0) {
            esp2_zeit_ms = zeit_ms;
        }
        bool esp2_da = (zeit_ms - esp2_zeit_ms) < 1000;

        /* To ESP2 at full rate if it is there; otherwise only once per second */
        if (esp2_da || ++anklopfen >= 1000 / MESS_PERIODE_MS) {
            anklopfen = 0;
            udp_senden(sock, &ziel_esp2, paket, laenge);
        }

        if (++teiler >= PI_TEILER) {
            teiler = 0;
            laenge = avtp_paket_bauen(&tx_pi, MSG_ID_MESSWERT, daten, paket);
            udp_senden(sock, &ziel_pi, paket, laenge);
            /* right after it the MOTORDREHZAHL (same stream, same counter) */
            laenge = avtp_paket_bauen(&tx_pi, MSG_ID_MOTORDREHZAHL, daten_motor, paket);
            udp_senden(sock, &ziel_pi, paket, laenge);
        }

        /* 6) Once per second, one line into the log */
        if (++ausgabe >= 1000 / MESS_PERIODE_MS) {
            ausgabe = 0;
            LOG_INF("Ausgang: %d.%02d U/min, Winkel %d.%02d Grad  |  Motor: %d U/min",
                    (int)(drehzahl_centi / 100), (int)(abs(drehzahl_centi) % 100),
                    (int)(winkel_centi / 100), (int)(abs(winkel_centi) % 100),
                    (int)runden(drehzahl_motor));
        }
    }
    return 0;
}
