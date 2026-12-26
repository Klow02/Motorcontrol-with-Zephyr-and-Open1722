/**
 * @file    motor.c
 * @brief   H-bridge driver implementation (PWM via LEDC + direction pins INA/INB).
 *
 * @details See motor.h for the truth table of INA/INB. Speed is set by the PWM pulse
 * width: pulse = period * |promille| / 1000.
 */
#include "motor.h"

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(motor, LOG_LEVEL_INF);

/**
 * @brief Behaviour at drive 0: 1 = brake (short-circuit the motor), 0 = coast.
 *
 * Braking is better for the control loop (the motor stops reliably).
 */
#define NULL_BREMST 1

/** @brief Devicetree node with the user-defined pins ("zephyr,user" in the overlay). */
#define BENUTZER DT_PATH(zephyr_user)
/** @brief PWM output (property @c pwms in the overlay: LEDC channel 0, 20 kHz). */
static const struct pwm_dt_spec pwm = PWM_DT_SPEC_GET(BENUTZER);
/** @brief Direction pin INA (property @c motor-ina-gpios). */
static const struct gpio_dt_spec pin_ina = GPIO_DT_SPEC_GET(BENUTZER, motor_ina_gpios);
/** @brief Direction pin INB (property @c motor-inb-gpios). */
static const struct gpio_dt_spec pin_inb = GPIO_DT_SPEC_GET(BENUTZER, motor_inb_gpios);

/* Optional enable pin (on the Monster Moto Shield: "EN/DIAG"). Only used if
 * "motor-en-gpios" is given in the overlay. */
#if DT_NODE_HAS_PROP(BENUTZER, motor_en_gpios)
/** @brief Defined only if the overlay provides @c motor-en-gpios. */
#define HAT_ENABLE 1
/** @brief Optional enable pin of the bridge (property @c motor-en-gpios). */
static const struct gpio_dt_spec pin_en = GPIO_DT_SPEC_GET(BENUTZER, motor_en_gpios);
#endif

/**
 * @brief Initializes the PWM and the direction pins; the motor starts braked.
 *
 * @details Checks that the devices are ready, sets INA/INB to inactive, switches the
 * optional enable pin on (bridge enabled) and finally calls motor_setzen(0).
 *
 * @retval 0       Success.
 * @retval -ENODEV PWM or GPIO devices are not ready (check the overlay).
 */
int motor_start(void)
{
    if (!pwm_is_ready_dt(&pwm) || !gpio_is_ready_dt(&pin_ina) || !gpio_is_ready_dt(&pin_inb)) {
        LOG_ERR("Motor-Pins/PWM nicht bereit - Overlay pruefen");
        return -ENODEV;
    }
    gpio_pin_configure_dt(&pin_ina, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&pin_inb, GPIO_OUTPUT_INACTIVE);
#ifdef HAT_ENABLE
    gpio_pin_configure_dt(&pin_en, GPIO_OUTPUT_ACTIVE);   /* switch the bridge on */
#endif
    motor_setzen(0);
    return 0;
}

/**
 * @brief Sets the motor drive in per mille (-1000 .. +1000, 0 = brake).
 *
 * @details Positive: INA=1, INB=0 (forward). Negative: INA=0, INB=1 (backward).
 * The speed is the PWM pulse width, @c period * |promille| / 1000.
 * At 0 both INA and INB are 0 and the PWM is set so that the motor is braked
 * (see #NULL_BREMST).
 *
 * @param promille  Drive from -1000 to +1000; values outside are clamped.
 */
void motor_setzen(int promille)
{
    if (promille > 1000) {
        promille = 1000;
    }
    if (promille < -1000) {
        promille = -1000;
    }

    if (promille == 0) {
        /* INA = INB = 0: the bridge short-circuits the motor (brake) */
        gpio_pin_set_dt(&pin_ina, 0);
        gpio_pin_set_dt(&pin_inb, 0);
        pwm_set_pulse_dt(&pwm, NULL_BREMST ? pwm.period : 0);
        return;
    }

    /* Direction via INA/INB, speed via the pulse width */
    gpio_pin_set_dt(&pin_ina, promille > 0);
    gpio_pin_set_dt(&pin_inb, promille < 0);

    uint32_t betrag = (uint32_t)(promille > 0 ? promille : -promille);
    uint32_t puls = (uint32_t)(((uint64_t)pwm.period * betrag) / 1000U);

    pwm_set_pulse_dt(&pwm, puls);
}
