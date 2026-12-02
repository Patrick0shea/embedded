/*
 * Bench self-test for the real car (build with -DCAR_SELFTEST=1).
 *
 * An interactive menu on the USB serial console that checks each part of
 * the car on its own (battery, gyro, ultrasonic, servo, bumpers, motors),
 * then measures the numbers the simulation needs: top speed, motor lag,
 * braking deceleration, effective track width and left/right mismatch.
 * See docs/hardware.md, "Bring-up".
 *
 * With CAR_SIM it runs unattended against the simulated car (QEMU), which
 * checks the test code and its measurement maths against known values.
 */
#pragma once

/* Run the self-test menu. Call after hal_init(); does not return. */
void selftest_run(void);
