/**
 * @file test_pid.c
 * @brief Host simulation test of the controller (common/regelung.c) with a simple motor model.
 *
 * @details
 * A simple DC motor with dead zone and inertia is simulated and controlled
 * with the real controller code.  Motor model:
 *  - speed follows the drive with a time constant of 0.15 s,
 *  - 1000 permille = 3000 U/min,
 *  - below 50 permille the motor does not move (static friction),
 *  - at drive exactly 0 the H-bridge brakes (time constant 0.03 s).
 * Test cases: speed 1500, ramp limit, reversal to -1000, angle 720 degrees,
 * angle back to -90 degrees, mode OFF.  Exit code = number of failed checks
 * (0 = all OK).
 */
#include <stdio.h>
#include <math.h>
#include "regelung.h"
#include "motor_protocol.h"

/** Simulated motor speed in U/min (rpm) and motor angle in degrees (multi-turn). */
static float rpm, winkel;

/**
 * @brief Advance the motor model by one time step.
 * @param promille Motor drive in permille (-1000..+1000).
 * @param dt       Time step in seconds.
 * @note Updates the globals rpm and winkel.
 */
static void motor_schritt(float promille, float dt)
{
    float ziel = promille / 1000.0f * 3000.0f;        /* target speed for this drive */
    if (fabsf(promille) < 50.0f) ziel = 0.0f;         /* dead zone: static friction */
    /* Drive exactly 0 = H-bridge brakes (both inputs low) -> motor stops quickly */
    float tau = (promille == 0.0f) ? 0.03f : 0.15f;   /* time constant in seconds */
    rpm += (ziel - rpm) * dt / tau;                   /* first-order lag */
    winkel += rpm / 60.0f * 360.0f * dt;              /* integrate speed -> angle */
}

/**
 * @brief Compare a measured value with the expected one and print the result.
 * @param name Description printed in front of the numbers.
 * @param ist  Measured (simulated) value.
 * @param soll Expected value.
 * @param tol  Allowed absolute deviation.
 * @return 0 if |ist - soll| <= tol (OK), else 1 (error) - to be summed up as error count.
 */
static int pruefe(const char *name, float ist, float soll, float tol)
{
    int ok = fabsf(ist - soll) <= tol;
    printf("%-34s ist %9.2f  soll %9.2f  -> %s\n", name, ist, soll, ok ? "OK" : "FEHLER");
    return ok ? 0 : 1;
}

/**
 * @brief Runs the six test cases and prints a verdict.
 * @return Number of failed checks (0 = test passed).
 */
int main(void)
{
    const float dt = 0.01f;                      /* control period 10 ms */
    struct regelung r; int fehler = 0;           /* controller state, error counter */
    regelung_init(&r);

    /* 1) Run up to 1500 U/min (3 s simulated) */
    for (int i = 0; i < 300; i++) { motor_schritt(regelung_schritt(&r, MODE_DREHZAHL, 1500, rpm, winkel, dt), dt); }
    fehler += pruefe("Drehzahl 1500 nach 3 s", rpm, 1500, 15);
    printf("   Rampe: aktiver Soll = %.1f\n", regelung_aktiver_soll(&r, 1500));

    /* 2) Ramp: after 0.1 s the setpoint may only have advanced ~200 U/min */
    regelung_init(&r); rpm = 0;
    for (int i = 0; i < 10; i++) motor_schritt(regelung_schritt(&r, MODE_DREHZAHL, 3000, rpm, winkel, dt), dt);
    fehler += pruefe("Rampe nach 0.1 s (2000 U/min/s)", regelung_aktiver_soll(&r, 3000), 200, 1);

    /* 3) Reverse to -1000 U/min */
    for (int i = 0; i < 400; i++) motor_schritt(regelung_schritt(&r, MODE_DREHZAHL, -1000, rpm, winkel, dt), dt);
    fehler += pruefe("Drehzahl -1000 (rueckwaerts)", rpm, -1000, 15);

    /* 4) Move to an angle of 720 degrees */
    regelung_init(&r); rpm = 0; winkel = 0;
    for (int i = 0; i < 800; i++) motor_schritt(regelung_schritt(&r, MODE_WINKEL, 720, rpm, winkel, dt), dt);
    fehler += pruefe("Winkel 720 nach 8 s", winkel, 720, 1.5f);
    fehler += pruefe("  Rest-Drehzahl", rpm, 0, 0.5f);

    /* 5) Move back to -90 degrees */
    for (int i = 0; i < 1000; i++) motor_schritt(regelung_schritt(&r, MODE_WINKEL, -90, rpm, winkel, dt), dt);
    fehler += pruefe("Winkel -90 nach 10 s", winkel, -90, 1.5f);

    /* 6) Mode OFF: output must be 0 */
    float aus = regelung_schritt(&r, MODE_AUS, 0, rpm, winkel, dt);
    fehler += pruefe("MODE_AUS -> Ausgang", aus, 0, 0.001f);

    printf(fehler ? "\nTEST FEHLGESCHLAGEN\n" : "\nRegelungs-Test OK\n");
    return fehler;
}
