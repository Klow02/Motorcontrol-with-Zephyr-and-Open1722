/**
 * @file    motor.h
 * @brief   H-bridge driver interface (ESP2). Implementation: motor.c.
 *
 * @details
 * Works with the SparkFun Monster Moto Shield (VNH2SP30) AND with a standard
 * H-bridge that has "PWM + 2 direction pins" (e.g. an L298N module:
 * ENA = PWM, IN1 = INA, IN2 = INB). Both are driven identically:
 *
 * | INA | INB | Effect                                          |
 * |-----|-----|-------------------------------------------------|
 * |  1  |  0  | Motor turns forward, speed = PWM duty cycle      |
 * |  0  |  1  | Motor turns backward, speed = PWM duty cycle     |
 * |  0  |  0  | Motor is short-circuited = BRAKE                 |
 *
 * The pins are defined in the overlay (boards/ *.overlay) in the node "zephyr,user".
 */
#ifndef MOTOR_H
#define MOTOR_H

/**
 * @brief Initializes the PWM and the direction pins (the motor starts braked).
 *
 * @retval 0       Success.
 * @retval -ENODEV PWM or GPIO devices are not ready (check the overlay).
 */
int motor_start(void);

/**
 * @brief Sets the motor drive in per mille.
 *
 * @param promille  Drive from -1000 (full backward) to +1000 (full forward);
 *                  0 = brake. Values outside the range are clamped.
 */
void motor_setzen(int promille);

#endif /* MOTOR_H */
