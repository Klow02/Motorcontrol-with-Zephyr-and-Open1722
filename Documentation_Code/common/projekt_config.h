/**
 * @file projekt_config.h
 * @brief ALL project settings in ONE place.
 *
 * @details This file is included by ESP1 (encoder) and ESP2 (controller).
 * The Pi program (pi_dashboard/dashboard.py) repeats the same numbers at the
 * top of the script - if you change something here (IP, port, stream ID),
 * change it there as well.
 *
 * Sections: 1) WLAN and IP addresses, 2) IEEE 1722 streams and UDP ports,
 * 3) CAN bus, 4) encoder and gearbox, 5) timing.
 *
 * @see motor_protocol.h, netzwerk.h, pi_dashboard/dashboard.py
 * @defgroup config Project configuration
 * @{
 */
#ifndef PROJEKT_CONFIG_H
#define PROJEKT_CONFIG_H

/** @name 1) WLAN and IP addresses
 *  <-- ENTER YOUR VALUES HERE
 *
 * The Raspberry Pi acts as the WLAN access point (router) itself. The ESPs
 * connect to THIS network. SSID and password must match exactly what
 * pi_dashboard/setup_access_point.sh configures on the Pi (password: at least
 * 8 characters, otherwise the Pi refuses it). All participants have fixed IP
 * addresses so that they find each other without any discovery.
 * The ESP32-C6 supports 2.4 GHz WLAN only.
 * @{ */
/* ---------------------------------------------------------------------
 * 1) WLAN und IP-Adressen   <-- HIER DEINE WERTE EINTRAGEN
 * ---------------------------------------------------------------------
 * Der Raspberry Pi spielt selbst den WLAN-Access-Point (Router). Die ESPs
 * verbinden sich mit DIESEM Netz. SSID und Passwort muessen exakt zu dem
 * passen, was pi_dashboard/setup_access_point.sh auf dem Pi einrichtet
 * (Passwort: mindestens 8 Zeichen, sonst lehnt der Pi es ab).
 * Alle Teilnehmer haben feste IP-Adressen, damit sie sich ohne Suche finden.
 * Der ESP32-C6 kann nur 2,4 GHz WLAN.                                    */
#define WIFI_SSID       "MotorRegelung"   /**< Name of the access point network. */
#define WIFI_PASSWORT   "motor12345"      /**< WPA2 password (>= 8 characters). */

#define IP_ESP1         "192.168.4.51"   /**< Encoder node (ESP1).               */
#define IP_ESP2         "192.168.4.52"   /**< Controller node (ESP2).            */
#define IP_PI           "192.168.4.1"    /**< Raspberry Pi (= access point).     */
#define IP_NETMASK      "255.255.255.0"  /**< Subnet mask of the Pi network.     */
#define IP_GATEWAY      "192.168.4.1"    /**< Gateway = the Pi.                  */
/** @} */

/** @name 2) IEEE 1722 (Open1722): streams and UDP ports
 *
 * In IEEE 1722 every "talker" sends its own data stream identified by a
 * 64-bit Stream-ID. We have three streams, each one gets a UDP port:
 *
 * | Stream   | Sender -> receiver   | Port  |
 * |----------|----------------------|-------|
 * | SOLLWERT | Pi   -> ESP2         | 17221 |
 * | MESSWERT | ESP1 -> ESP2 and Pi  | 17222 |
 * | REGLER   | ESP2 -> Pi           | 17223 |
 *
 * A fourth port (PORT_HALLO) carries a small keep-alive from ESP2 to ESP1.
 * @{ */
/* ---------------------------------------------------------------------
 * 2) IEEE 1722 (Open1722): Streams und UDP-Ports
 * ---------------------------------------------------------------------
 * In IEEE 1722 sendet jeder "Talker" einen eigenen Datenstrom mit einer
 * 64-Bit Stream-ID. Wir haben drei Strome, jeder bekommt einen UDP-Port:
 *
 *   Strom        Sender -> Empfaenger        Port
 *   SOLLWERT     Pi     -> ESP2              17221
 *   MESSWERT     ESP1   -> ESP2 und Pi       17222
 *   REGLER       ESP2   -> Pi                17223
 */
#define PORT_SOLLWERT   17221   /**< UDP port of the SOLLWERT (setpoint) stream, Pi -> ESP2.    */
#define PORT_MESSWERT   17222   /**< UDP port of the MESSWERT (measurement) stream, ESP1 -> ESP2/Pi. */
#define PORT_REGLER     17223   /**< UDP port of the REGLER (controller status) stream, ESP2 -> Pi. */
#define PORT_HALLO      17224   /**< ESP2 -> ESP1: "I am here" keep-alive (see esp2 main.c) */

#define STREAM_ID_SOLLWERT  0xAABBCCDD01000001ULL  /**< 64-bit Stream-ID of the SOLLWERT stream.  */
#define STREAM_ID_MESSWERT  0xAABBCCDD02000001ULL  /**< 64-bit Stream-ID of the MESSWERT stream.  */
#define STREAM_ID_REGLER    0xAABBCCDD03000001ULL  /**< 64-bit Stream-ID of the REGLER stream.    */
/** @} */

/** @name 3) CAN bus (ESP1 and ESP2 each send messages onto the bus)
 *  @{ */
/* ---------------------------------------------------------------------
 * 3) CAN-Bus (ESP1 und ESP2 senden je eine Nachricht auf den Bus)
 * --------------------------------------------------------------------- */
#define CAN_BITRATE     500000          /**< CAN bit rate in bit/s (500 kbit/s); must match the overlay. */
/** @} */

/** @name 4) Encoder (ESP1 only)
 *
 * ENCODER_PULSES_PER_REV: pulses per revolution of the encoder shaft and per
 * channel. See the datasheet of your motor, e.g. "11 PPR" at the motor x 30:1
 * gearbox = 330 PPR. Both edges of both channels are evaluated ("4x
 * decoding"), so the resolution is ENCODER_COUNTS_PER_REV = 4 x PULSES_PER_REV.
 * ENCODER_RICHTUNG: set to -1 if "forward" counts negative.
 * @{ */
/* ---------------------------------------------------------------------
 * 4) Encoder (nur ESP1)
 * ---------------------------------------------------------------------
 * ENCODER_PULSES_PER_REV: Impulse pro Umdrehung an Encoderwelle
 *   und pro Kanal. Steht im Datenblatt deines Motors, z.B.
 *   "11 PPR" am Motor x 30:1 Getriebe = 330 PPR.
 * Wir werten beide Flanken beider Kanaele aus ("4-fach"), dadurch ist
 * die Aufloesung  ENCODER_COUNTS_PER_REV = 4 x PULSES_PER_REV.
 * ENCODER_RICHTUNG: auf -1 setzen, wenn "vorwaerts" negativ zaehlt.       */
#define ENCODER_PULSES_PER_REV 3                          /**< Pulses per encoder-shaft revolution and channel. */
#define ENCODER_COUNTS_PER_REV  (4 * ENCODER_PULSES_PER_REV) /**< Counts per revolution with 4x decoding.       */
#define ENCODER_RICHTUNG        1                         /**< Counting direction: +1 or -1.                    */
/** @} */

/** @name 4b) Gearbox (only ESP1 calculates with it)
 *
 *  - GETRIEBE_VORHANDEN:    0 = no gearbox (motor shaft = output), 1 = gearbox
 *  - GETRIEBE_UEBERSETZUNG: motor revolutions per output revolution (30.0 = "30:1")
 *  - ENCODER_AM_MOTOR:      1 = encoder on the motor shaft (BEFORE the gearbox),
 *                           0 = encoder at the gearbox output (AFTER the gearbox)
 *  - ENCODER_PULSES_PER_REV (above) applies to the shaft the encoder sits on.
 * @{ */
/* 4b) Getriebe (nur ESP1 rechnet damit)
 * GETRIEBE_VORHANDEN    0 = kein Getriebe (Motorwelle = Ausgang), 1 = Getriebe
 * GETRIEBE_UEBERSETZUNG Motorumdrehungen pro Umdrehung des Ausgangs (30.0 = "30:1")
 * ENCODER_AM_MOTOR      1 = Encoder auf der Motorwelle (VOR dem Getriebe)
 *                       0 = Encoder am Getriebeausgang (NACH dem Getriebe)
 * ENCODER_PULSES_PER_REV (oben) gilt fuer die Welle, an der der Encoder sitzt. */
#define GETRIEBE_VORHANDEN     1        /**< 1 = gearbox present, 0 = none  <-- adjust */
#define GETRIEBE_UEBERSETZUNG  48.0f    /**< Gear ratio (motor rev. per output rev.) <-- adjust */
#define ENCODER_AM_MOTOR       1        /**< 1 = encoder on motor shaft, 0 = on output shaft <-- adjust */
/** @} */

/** @name Derived conversion factors (do not change)
 *  Multiply a value measured on the encoder shaft by these factors:
 *  - UEBERSETZUNG:   effective gear ratio (1.0 without gearbox)
 *  - FAKTOR_MOTOR:   encoder shaft -> motor shaft
 *  - FAKTOR_AUSGANG: encoder shaft -> output shaft
 *  @{ */
/* Ab hier nichts aendern: Umrechnungsfaktoren */
#if GETRIEBE_VORHANDEN
#define UEBERSETZUNG    GETRIEBE_UEBERSETZUNG
#else
#define UEBERSETZUNG    1.0f
#endif
#if ENCODER_AM_MOTOR
#define FAKTOR_MOTOR    1.0f                    /* Encoder-Welle -> Motorwelle    */
#define FAKTOR_AUSGANG  (1.0f / UEBERSETZUNG)   /* Encoder-Welle -> Ausgangswelle */
#else
#define FAKTOR_MOTOR    UEBERSETZUNG
#define FAKTOR_AUSGANG  1.0f
#endif
/** @} */

/** @name 5) Timing
 *  @{ */
/* ---------------------------------------------------------------------
 * 5) Zeitverhalten
 * --------------------------------------------------------------------- */
#define MESS_PERIODE_MS     10   /**< ESP1 measures + sends every 10 ms (100 Hz). */
#define REGEL_PERIODE_MS    10   /**< ESP2 runs the controller every 10 ms (100 Hz). */
#define PI_TEILER           5    /**< Only every 5th measurement/status goes to the Pi
                                      (= 20 Hz): enough for the display.        */
#define TIMEOUT_MESSWERT_MS 200  /**< ESP2: no measurement for this long (ms) -> motor off. */
#define TIMEOUT_SOLLWERT_MS 1000 /**< ESP2: no setpoint from the Pi for this long (ms) -> motor off. */
/** @} */

/** @} */ /* end of group config */

#endif /* PROJEKT_CONFIG_H */
