/* Based on Dr. Ford's motor_control.h in Team 9 Milestone 2.
 * Preserves the actual Mega wiring, PID gains and encoder assignments.
 */
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H
#include <Arduino.h>
#include <Encoder.h>
// Existing M2 motor driver pins.
#define RMOTOR 0
#define RMOTOR_DIR_A 8
#define RMOTOR_DIR_B 7
#define RMOTOR_SPD 9
#define LMOTOR 1
#define LMOTOR_DIR_A 11
#define LMOTOR_DIR_B 12
#define LMOTOR_SPD 10
// Update interval in milliseconds and original M2 PID gains.
#define PID_INT 20
const float K_P = 0.1f, K_I = 0.001f, K_D = 0.0f;
// Previous samples and accumulated speed errors for feedback control.
long last_enc_l = 0, last_enc_r = 0;
unsigned long last_pid_time = 0;
long err_int_l = 0, err_int_r = 0;
long last_speed_l = 0, last_speed_r = 0;
// Existing quadrature encoder connections (Mega interrupt-capable pins).
Encoder enc_r(18, 2);
Encoder enc_l(3, 19);

/** Configure both motor drivers. */
void initMotors() {
  pinMode(LMOTOR_DIR_A, OUTPUT); pinMode(LMOTOR_DIR_B, OUTPUT); pinMode(LMOTOR_SPD, OUTPUT);
  pinMode(RMOTOR_DIR_A, OUTPUT); pinMode(RMOTOR_DIR_B, OUTPUT); pinMode(RMOTOR_SPD, OUTPUT);
}

/** Set motor direction and PWM duty cycle.
 * @param motor LMOTOR or RMOTOR.
 * @param speed Signed PWM command from -255 to 255 (not ticks/sec).
 */
void motorOn(int motor, int speed) {
  speed = constrain(speed, -255, 255);
  const int a = motor == LMOTOR ? LMOTOR_DIR_A : RMOTOR_DIR_A;
  const int b = motor == LMOTOR ? LMOTOR_DIR_B : RMOTOR_DIR_B;
  const int pwm = motor == LMOTOR ? LMOTOR_SPD : RMOTOR_SPD;
  digitalWrite(a, speed > 0); digitalWrite(b, !(speed > 0));
  analogWrite(pwm, abs(speed));
}

/** Brake one motor using the established M2 driver logic.
 * @param motor LMOTOR or RMOTOR.
 */
void motorHalt(int motor) {
  digitalWrite(motor == LMOTOR ? LMOTOR_DIR_A : RMOTOR_DIR_A, LOW);
  digitalWrite(motor == LMOTOR ? LMOTOR_DIR_B : RMOTOR_DIR_B, LOW);
  digitalWrite(motor == LMOTOR ? LMOTOR_SPD : RMOTOR_SPD, HIGH);
}

/** Reset speed controller and synchronize encoder/time history. */
void resetPID() {
  last_speed_l = last_speed_r = 0;
  err_int_l = err_int_r = 0;
  last_enc_l = enc_l.read(); last_enc_r = enc_r.read();
  last_pid_time = millis();
}

/** Compare requested and measured wheel speeds, then update motor PWM.
 * @param speed_l Desired left speed in signed encoder ticks/sec.
 * @param speed_r Desired right speed in signed encoder ticks/sec.
 * @param report True to print measured wheel speeds to Serial Monitor.
 */
void updatePID(long speed_l, long speed_r, bool report) {
  const unsigned long now = millis();
  const unsigned long elapsed = now - last_pid_time;
  if (elapsed < PID_INT) return;
  const long dt = (long)elapsed;
  const long curr_l = enc_l.read(), curr_r = enc_r.read();
  // Encoder count difference divided by elapsed seconds gives measured speed.
  const long measured_l = 1000L * (curr_l - last_enc_l) / dt;
  const long measured_r = 1000L * (curr_r - last_enc_r) / dt;
  const long err_l = speed_l - measured_l, err_r = speed_r - measured_r;
  // Bound the integral to limit windup during loaded and short motions.
  err_int_l = speed_l == 0 ? 0 : constrain(err_int_l + err_l * dt, -200000L, 200000L);
  err_int_r = speed_r == 0 ? 0 : constrain(err_int_r + err_r * dt, -200000L, 200000L);
  // Convert speed errors to PWM commands using the existing gains.
  const float u_l = K_P * err_l + K_I * err_int_l + K_D * (measured_l - last_speed_l) / dt;
  const float u_r = K_P * err_r + K_I * err_int_r + K_D * (measured_r - last_speed_r) / dt;
  if (speed_l == 0) motorHalt(LMOTOR);
  else motorOn(LMOTOR, (int)constrain(u_l, -255.0f, 255.0f));
  if (speed_r == 0) motorHalt(RMOTOR);
  else motorOn(RMOTOR, (int)constrain(u_r, -255.0f, 255.0f));
  last_enc_l = curr_l; last_enc_r = curr_r; last_pid_time = now;
  last_speed_l = measured_l; last_speed_r = measured_r;
  if (report) {
    Serial.print(F("L ticks/s=")); Serial.print(measured_l);
    Serial.print(F(" R ticks/s=")); Serial.println(measured_r);
  }
}
#endif
