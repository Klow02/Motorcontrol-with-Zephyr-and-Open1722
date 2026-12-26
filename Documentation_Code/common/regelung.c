/**
 * @file regelung.c
 * @brief Implementation of the speed and angle control.
 *
 * @details
 * ### Speed mode
 *  -# Ramp: the setpoint approaches the target by at most RAMPE_RPM_PRO_S.
 *  -# Feed-forward: drive = ramp setpoint / MOTOR_MAX_RPM * 1000 per mille.
 *  -# PI controller corrects what remains (load, voltage, friction).
 *
 * ### Angle mode
 *  -# The error is taken as the SHORTEST way (remainderf, range -180..+180 deg).
 *  -# PID controller computes the drive.
 *  -# Inside WINKEL_TOLERANZ_GRAD the motor is switched off and the I term cleared.
 *  -# Outside, the drive is at least MIN_PROMILLE (static friction).
 *
 * @see regelung.h
 * @ingroup regelung
 */
#include "regelung.h"

#include <math.h>

#include "motor_protocol.h"

/**
 * @brief Clamp a value to a range.
 * @param[in] x  Value.
 * @param[in] lo Lower limit.
 * @param[in] hi Upper limit.
 * @return @p x limited to [@p lo, @p hi].
 */
static float begrenzen(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

/**
 * @brief Set up both PID controllers from the tuning values in regelung.h.
 * @param[out] r Control state.
 */
void regelung_init(struct regelung *r)
{
    r->pid_drehzahl = (struct pid){ .kp = DREHZAHL_KP, .ki = DREHZAHL_KI, .kd = 0.0f,
                                    .aus_min = -1000.0f, .aus_max = 1000.0f,
                                    .i_max = DREHZAHL_I_MAX };
    r->pid_winkel   = (struct pid){ .kp = WINKEL_KP, .ki = WINKEL_KI, .kd = WINKEL_KD,
                                    .aus_min = -WINKEL_MAX_PROMILLE,
                                    .aus_max = WINKEL_MAX_PROMILLE,
                                    .i_max = WINKEL_I_MAX };
    pid_reset(&r->pid_drehzahl);
    pid_reset(&r->pid_winkel);
    r->betriebsart = MODE_AUS;
    r->soll_rampe_rpm = 0.0f;
}

/**
 * @brief One control step (see regelung.h).
 *
 * @param[in,out] r           Control state.
 * @param[in]     betriebsart Operating mode.
 * @param[in]     soll        Setpoint (rpm or degrees).
 * @param[in]     ist_rpm     Measured speed (rpm).
 * @param[in]     ist_winkel  Measured angle (degrees).
 * @param[in]     dt_s        Time step (s).
 * @return Motor drive in per mille.
 */
float regelung_schritt(struct regelung *r, int betriebsart, float soll,
                       float ist_rpm, float ist_winkel, float dt_s)
{
    /* When the mode changes: restart the controllers "fresh" so that no old
     * values cause a jerk. The ramp starts at the current speed (not at 0). */
    if (betriebsart != r->betriebsart) {
        r->betriebsart = betriebsart;
        pid_reset(&r->pid_drehzahl);
        pid_reset(&r->pid_winkel);
        r->soll_rampe_rpm = ist_rpm;
    }

    if (betriebsart == MODE_DREHZAHL) {
        /* 1) Ramp: approach the target setpoint only in small steps */
        float max_schritt = RAMPE_RPM_PRO_S * dt_s;
        float diff = soll - r->soll_rampe_rpm;
        r->soll_rampe_rpm += begrenzen(diff, -max_schritt, max_schritt);

        /* 2) Feed-forward: roughly this much PWM the motor needs */
        float vorsteuerung = r->soll_rampe_rpm / MOTOR_MAX_RPM * 1000.0f;

        /* 3) The PI controller corrects the rest (load, voltage, friction) */
        float korrektur = pid_rechnen(&r->pid_drehzahl, r->soll_rampe_rpm, ist_rpm, dt_s);

        return begrenzen(vorsteuerung + korrektur, -1000.0f, 1000.0f);
    }

    if (betriebsart == MODE_WINKEL) {
    /* Shortest angular distance to the target (-180..+180 deg): the motor
     * takes the short way round instead of unwinding whole revolutions. */
    float fehler = remainderf(soll - ist_winkel, 360.0f);
    float aus = pid_rechnen(&r->pid_winkel, ist_winkel + fehler, ist_winkel, dt_s);

        /* Target (almost) reached: motor off and clear the I term, otherwise
         * the motor keeps "humming" around the target position. */
        if (fabsf(fehler) < WINKEL_TOLERANZ_GRAD) {
            r->pid_winkel.integral = 0.0f;
            return 0.0f;
        }
        /* A very small drive would not move the motor (static friction)
         * -> raise it to the minimum value, keeping the direction. */
        if (fabsf(aus) < MIN_PROMILLE) {
            aus = (aus < 0.0f) ? -MIN_PROMILLE : MIN_PROMILLE;
        }
        return aus;
    }

    /* MODE_AUS (or unknown): motor off */
    r->soll_rampe_rpm = ist_rpm;
    return 0.0f;
}

/**
 * @brief Return the setpoint the controller currently follows.
 * @param[in] r    Control state.
 * @param[in] soll User setpoint.
 * @return Ramp value (speed mode), user angle (angle mode), otherwise 0.
 */
float regelung_aktiver_soll(const struct regelung *r, float soll)
{
    return (r->betriebsart == MODE_DREHZAHL) ? r->soll_rampe_rpm :
           (r->betriebsart == MODE_WINKEL)   ? soll : 0.0f;
}
