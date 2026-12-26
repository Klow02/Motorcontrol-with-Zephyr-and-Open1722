/**
 * @file regelung.h
 * @brief The actual motor control (runs on ESP2).
 *
 * @details All the logic "setpoint + measured value -> motor drive" lives here:
 *  - Mode SPEED (MODE_DREHZAHL): ramp + feed-forward + PI controller
 *  - Mode ANGLE (MODE_WINKEL):   PID controller with tolerance window and a
 *    minimum drive against static friction
 *
 * Plain C without Zephyr, therefore testable on a PC (tests/test_pid.c).
 *
 * Units in this file: speed in rpm, angle in degrees, output in per mille
 * (-1000 .. +1000 = -100 % .. +100 % PWM). All values refer to the OUTPUT shaft
 * (after the gearbox, see motor_protocol.h).
 *
 * @see pid.h, motor_protocol.h, esp2_regler/src/main.c
 * @ingroup regelung
 */
#ifndef REGELUNG_H
#define REGELUNG_H

#include "pid.h"

/** @defgroup regelung Motor control
 *  @brief Speed and angle control built from two PID controllers.
 *  @{
 */

/** @name Tuning values (adapt them to your motor!)
 *  @{ */

/** Speed of the motor at 100 % PWM without load (datasheet, at the output shaft), in rpm.
 *  The feed-forward uses it to compute a starting drive; the controller then
 *  only has to correct the rest. */
#define MOTOR_MAX_RPM            100.0f

/** How fast the speed setpoint may change (ramp in rpm per second). Prevents
 *  current peaks and jerking on setpoint jumps. */
#define RAMPE_RPM_PRO_S          42.0f

/** Speed PI controller (output in per mille). First raise kp, then ki. */
#define DREHZAHL_KP              12.0f
#define DREHZAHL_KI              57.6f   /**< Speed controller: integral gain.                  */
#define DREHZAHL_I_MAX           400.0f  /**< Speed controller: limit of the I term (per mille). */

/** Angle PID controller (error in degrees -> output in per mille). */
#define WINKEL_KP                288.0f
#define WINKEL_KI                96.0f    /**< Angle controller: integral gain.            */
#define WINKEL_KD                19.2f    /**< Angle controller: derivative gain.          */
#define WINKEL_I_MAX             150.0f   /**< Angle controller: limit of the I term (per mille). */
#define WINKEL_MAX_PROMILLE      250.0f   /**< In angle mode the drive never exceeds this (per mille). */
#define WINKEL_TOLERANZ_GRAD     2.0f     /**< Inside this error (degrees): target reached, motor off. */
#define MIN_PROMILLE             60.0f    /**< Below this drive the motor does not move because of
                                               static friction -> if needed give at least this much (per mille). */
/** @} */

/**
 * @brief State of the whole control (two PID controllers + ramp).
 */
struct regelung {
    struct pid pid_drehzahl;  /**< PI controller used in speed mode.                 */
    struct pid pid_winkel;    /**< PID controller used in angle mode.                */
    int   betriebsart;        /**< Current mode: MODE_AUS / MODE_DREHZAHL / MODE_WINKEL. */
    float soll_rampe_rpm;     /**< Speed setpoint after the ramp (rpm).              */
};

/**
 * @brief Initialise the controllers with the tuning values above.
 * @param[out] r Control state to initialise.
 */
void regelung_init(struct regelung *r);

/**
 * @brief Run one control step.
 *
 * @param[in,out] r          Control state.
 * @param[in]     betriebsart MODE_AUS / MODE_DREHZAHL / MODE_WINKEL.
 * @param[in]     soll        rpm (speed mode) or degrees (angle mode).
 * @param[in]     ist_rpm     Measured speed from ESP1 in rpm.
 * @param[in]     ist_winkel  Measured angle from ESP1 in degrees.
 * @param[in]     dt_s        Time since the last call in seconds.
 * @return Motor drive in per mille (-1000 .. +1000).
 */
float regelung_schritt(struct regelung *r, int betriebsart, float soll,
                       float ist_rpm, float ist_winkel, float dt_s);

/**
 * @brief The setpoint the controller is really following right now.
 *
 * For speed mode this is the value after the ramp, for angle mode the entered
 * angle. It is sent out on CAN / to the Pi as "controlled setpoint".
 *
 * @param[in] r    Control state.
 * @param[in] soll The setpoint as entered by the user.
 * @return Active setpoint (rpm or degrees; 0 when off).
 */
float regelung_aktiver_soll(const struct regelung *r, float soll);

/** @} */ /* end of group regelung */

#endif /* REGELUNG_H */
