/**
 * @file pid.c
 * @brief Implementation of the PID controller.
 * @see pid.h
 * @ingroup pid
 */
#include "pid.h"

/**
 * @brief Clamp a value to a range.
 * @param[in] x  Value to clamp.
 * @param[in] lo Lower limit.
 * @param[in] hi Upper limit.
 * @return @p x limited to [@p lo, @p hi].
 */
static float begrenzen(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/**
 * @brief Clear integral and derivative memory.
 * @param[in,out] p Controller to reset.
 */
void pid_reset(struct pid *p)
{
    p->integral = 0.0f;
    p->letzter_ist = 0.0f;
    p->hat_letzten_ist = false;
}

/**
 * @brief One PID step (see pid.h for the formulas).
 *
 * @param[in,out] p    Controller.
 * @param[in]     soll Setpoint.
 * @param[in]     ist  Measured value.
 * @param[in]     dt_s Time step in seconds.
 * @return Output limited to [aus_min, aus_max].
 */
float pid_rechnen(struct pid *p, float soll, float ist, float dt_s)
{
    float fehler = soll - ist;

    /* P term */
    float p_anteil = p->kp * fehler;

    /* I term: accumulate, but limit ("anti-windup").
     * Without the limit the value would keep growing while the motor is
     * blocked and would overshoot for a long time after it is released. */
    p->integral += p->ki * fehler * dt_s;
    p->integral = begrenzen(p->integral, -p->i_max, p->i_max);

    /* D term acts on the measured value (not on the error): this avoids a
     * big kick when the setpoint changes suddenly. */
    float d_anteil = 0.0f;
    if (p->hat_letzten_ist && dt_s > 0.0f) {
        d_anteil = -p->kd * (ist - p->letzter_ist) / dt_s;
    }
    p->letzter_ist = ist;
    p->hat_letzten_ist = true;

    return begrenzen(p_anteil + p->integral + d_anteil, p->aus_min, p->aus_max);
}
