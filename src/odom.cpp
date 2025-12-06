#include "Motor.h"
#include "chassis.h"
#include "config.h"
#include "imu.h"
#include "utils.h"

#include "hardware/pio.h"
#include "hardware/structs/pio.h"
#include "pico/mutex.h"
#include "quadrature_encoder.pio.h"

#include <atomic>
#include <cmath>
#include <cstdio>

MotorController chassis::driveLeftController = //kp, ki, kd
  MotorController(2, 0, 1.25, 8, 0, 0); //WORKS WORKS WORKS KINDA BUT NOT RLY
   //MotorController(2, 0, 0.2, 8, 0, 0); // works, hits walls
  //  MotorController(1, 0, 1.8, 9, 0, 0); // ts works

    // MotorController(1, 0, 0.6, 0, 0, 0); // ts testing
    // MotorController(1.2, 0.01, 1.0, 9, 1.7, 0.002); //gpt




MotorController chassis::driveRightController =
  MotorController(2, 0, 1.25, 8, 0, 0); //WORKS WORKS WORKS KINDA BUT NOT RLY
   //MotorController(2, 0, 0.2, 8, 0, 0); // // works, hits walls
  //  MotorController(1, 0, 1.8, 9, 0, 0); // ts works just use .8 on kp if it dies
    // MotorController(1, 0, 0.6, 0, 0, 0); // ts testing
    // MotorController(1.2, 0.01, 1.0, 9, 1.7, 0.002); //gpt

mutex_t *odometryLock = new mutex_t();

#define ODOM_DEBUG false

LRT resetValues = {0, 0, 0};
LRT prevSensors = {0, 0, 0};

Position *state = new Position({0, 0, 0});
LRT *chassis::velocity = new LRT({0, 0, 0});

/**
 * Normalizes the sensor data to account for factors such as
 * gear ratio, encoder ticks, etc.
 *
 * @note - marked inline to reduce overhead of function calls
 *       - marked static so only accessible in odom.cpp
 *
 * @param position - raw position
 */
// inline static double readSensorData(pio_hw_t *pio) {
//   // count time by 14-counts-per-revolution and the approximate 20.4:1 gear
//   // ratio (for extra credit, the exact ratio is 244904:12000 or 30613:1500).
//   int rawCount = quadrature_encoder_get_count(pio, 0);

//   // printf("[debug] [raw] encoder counts: %d\n", rawCount);

//   // return (float)rawCount / 14 / (244984.0f / 12000) * 6.5f * M_PI;

//   return (float)rawCount / 1060.5 * 6.5f * M_PI;
// }
inline static double readSensorData(pio_hw_t *pio) {
    const double COUNTS_PER_WHEEL_REV = 2248.86;   // measured, already quadrature-corrected
    const double WHEEL_DIAMETER_IN = 7.3025;          // inches
    const double WHEEL_CIRCUMFERENCE = WHEEL_DIAMETER_IN * M_PI;

    int rawCount = quadrature_encoder_get_count(pio, 0);

    return (double)rawCount / COUNTS_PER_WHEEL_REV * WHEEL_CIRCUMFERENCE;
}

void chassis::doOdometryTick() {
  // lock mutex
  if (!mutex_enter_timeout_ms(odometryLock, 500)) {
    printf("WARN ! Tracking failed to aquire mutex after 500ms.");
    return;
  };

  // 1. Store the current encoder values
  double left = readSensorData(pio0);
  double right = readSensorData(pio1);

  // 2. Calculate delta values
  double dL = left - prevSensors.left;
  double dR = right - prevSensors.right;

  // 3. Update the previous values
  prevSensors.left = left;
  prevSensors.right = right;

  // Calculate motor velocities
  velocity->left = dL / 0.01f;
  velocity->right = dR / 0.01f;
  // velocity->left = dL;
  // velocity->right = dR;

  // 5. Calculate new orientation
  double newTheta = getHeading() * M_PI / 180.0f;
  newTheta -= resetValues.theta;

  // flip
  newTheta = 2.0f * M_PI - newTheta;
  newTheta = utils::angleSquish(newTheta, true);

  // 6. Calculate change in orientation
  double dTheta = newTheta - state->theta;
  double d = (dL + dR) / 2;

  // 7. Update the state
  state->y += d * cos(state->theta + dTheta / 2);
  state->x += d * sin(state->theta + dTheta / 2);
  state->theta = newTheta;

  // unlock mutex
  mutex_exit(odometryLock);
}

void chassis::odometryTask() {
  int i = 0;
  // left = 0;
  // right = 0;
  while (true) {
    doOdometryTick();
      // printf("[debug] velocity: %f, %f", left, right);

    if (robotStarted) {

    float leftSpeed =
        chassis::driveLeftController.update(chassis::velocity->left);
    float rightSpeed =
        chassis::driveRightController.update(chassis::velocity->right);
    chassis::move(leftSpeed, rightSpeed);

    }
    if (++i == 10) {
      i = 0;
      auto pos = chassis::getPosition(true);
      printf("[debug] x: %f, y: %f, h: %f\n", pos.x, pos.y, pos.theta);
    }

    sleep_ms(10);
  }
}

void chassis::setPose(const Position &newState, bool setTheta) {
  mutex_enter_blocking(odometryLock);

  state->x = newState.x;
  state->y = newState.y;

  if (setTheta) {
    resetValues.theta = getHeading() * M_PI / 180;
  }

  printf("[odom] Position reset to (%f, %f, %f)", state->x, state->y,
         state->theta * 180 / M_PI);

  mutex_exit(odometryLock);
}

void chassis::initializeOdometry() {
  mutex_init(odometryLock);

  for (int i = 0; i < 100; i++) {
    getHeading();
    sleep_ms(10);
  }


  resetValues.theta = getHeading() * M_PI / 180;
  printf("[debug] reset theta: %f\n", resetValues.theta);
}

Position chassis::getPosition(bool degrees, bool standardPos) {
  mutex_enter_blocking(odometryLock);

  // get the state
  Position returnState =
      degrees ? Position({state->x, state->y,
                          static_cast<float>(state->theta * (180 / M_PI))})
              : *state;

  mutex_exit(odometryLock);

  // bearing -> standard form
  if (standardPos) {
    returnState.theta = utils::angleSquish(M_PI_2 - returnState.theta);
  }

  return returnState;
}

void chassis::moveVelocity(int left, int right) {
  chassis::driveLeftController.setTargetVelocity(left);
  chassis::driveRightController.setTargetVelocity(right);
}

void chassis::move(int left, int right) {
  // get direction
  bool leftFwd = left > 0;
  bool rightFwd = right > 0;

  // now take abs
  left = std::abs(left);
  right = std::abs(right);

  // and convert from [0, 127] to [0, 100]
  float leftSpeed = (float)left / 127 * 100;
  float rightSpeed = (float)right / 127 * 100;

  // now move
  driveLeft.spin(leftFwd, leftSpeed > 100 ? 100 : leftSpeed);
  driveRight.spin(rightFwd, rightSpeed > 100 ? 100 : rightSpeed);
}

