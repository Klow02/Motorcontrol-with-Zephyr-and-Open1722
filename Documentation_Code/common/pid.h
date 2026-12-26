/**
 * @file pid.h
 * @brief A simple PID controller.
 *
 * @details Computes a manipulated variable (here: motor drive) from a setpoint
 * ("Soll") and a measured value ("Ist"):
 *
 *     error  = setpoint - measured
 *     P term = kp * error                      (larger error -> more drive)
 *     I term = ki * sum(error * dt)            (removes a remaining offset)
 *     D term = -kd * d(measured)/dt            (damps, prevents overshoot)
 *
 * The controller is plain C without any Zephyr function, so it also runs on a
 * PC (see tests/test_pid.c).
 *
 * @see regelung.h for how two of these controllers are combined into the motor control
 * @ingroup pid
 */
#ifndef PID_H
#define PID_H

#include <stdbool.h>

/** @defgroup pid PID controller
 *  @brief Generic PID controller with output limit and anti-windup.
 *  @{
 */

/**
 * @brief Parameters and internal state of one PID controller.
 *
 * Fill the "settings" members before first use, then call pid_reset().
 */
struct pid {
    /* --- Settings (set by the user) --- */
    /** Gains: kp = proportional, ki = integral (per second), kd = derivative (seconds). */
    float kp, ki, kd;
    /** Output limits: the result is clamped to aus_min..aus_max (same unit as the output). */
    float aus_min, aus_max;
    float i_max;       /**< Limit of the integral term, +-i_max (anti-windup), in output units. */

    /* --- Internal state --- */
    float integral;         /**< Accumulated I term (already multiplied by ki). */
    float letzter_ist;      /**< Measured value of the previous step (for the D term). */
    bool  hat_letzten_ist;  /**< false until one step has run (no D term in the first step). */
};

/**
 * @brief Reset the internal state (e.g. when the operating mode changes).
 * @param[in,out] p Controller whose integral and D memory are cleared.
 */
void pid_reset(struct pid *p);

/**
 * @brief Run one controller step.
 *
 * @param[in,out] p    Controller (its state is updated).
 * @param[in]     soll Setpoint.
 * @param[in]     ist  Measured value (same unit as @p soll).
 * @param[in]     dt_s Time since the previous call in seconds.
 * @return Controller output, clamped to [aus_min, aus_max].
 */
float pid_rechnen(struct pid *p, float soll, float ist, float dt_s);

/** @} */ /* end of group pid */

#endif /* PID_H */
