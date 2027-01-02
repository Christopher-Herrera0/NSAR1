#pragma once

/**
 * Returns lift and wrist back to rest position on demand. 
 * Lift moves at max velocity, wrist velocity is throttled.
 */
void cascade_reset();

/**
 * Function Chris made to simplify debugging by printing variables to terminal using printf or std::cout
 */
void brain_log();

/**
 * Takes motor efficiency to recognize when the intake is jammed.
 * When the intake is jammed, it blocks driver inputs, stops the intake, spins it in reverse for a moment, and resumes driver input.
 */
void intake_antijam();

/**
 * Designed to allow driver to press a button and score automatically. 
 * Creates a way to consistently score without risk of driver mistake. 
 */
void stack_action();

/**
 * Blocks lift controls to make sure driver inputs do not interrupt function.
 */
extern volatile bool cascade_resetting;

/**
 * Blocks intake controls to make sure driver inputs do not interrupt function.
 */
extern volatile bool intake_jammed;

/**
 * Blocks driver inputs to make sure driver inputs do not interrupt function.
 */
extern volatile bool input_block;

/**
 * Chris's attempt at Distance Sensor Resets.
 * Takes in 2 distance sensors, and the 2 target distances each of them should be reading.
 * \note WORK IN PROGRESS, NOT FINISHED.
 */
int distanceCheck(pros::Distance distance_sensor1, pros::Distance distance_sensor2, 
                        okapi::QLength targetDistance1, okapi::QLength targetDistance2);

/**
 * Task that logs a multitude of motor and sensor data for later review.
 * Intended to help identify issues across the robot, such as bad motors or throttling which may be holding back the autonomous.
 * \note WORK IN PROGRESS, NOT FINISHED.
 */
void diagnostics_logs();

/**
 * Function handles the loop and ensures the motor reaches the target without the code interrupting the movement.
 * 
 * \note The difference between the parameters "pros::Motor p_motor" and "pros::Motor &p_motor" is whether the parameter is creating a new 
 * instance of an object or if the function will reference an existing instance of an object.
 */
void letFinish(pros::Motor &p_motor, double p_target);

/**
 * Function handles the loop and ensures the motor group reaches the target without the code interrupting the movement.
 */
void letFinish(pros::MotorGroup &p_motorgroup, double p_target);

/**
 * While loop wrapper, waits until distance reads a target outside the upper and lower intervals.
 */
void waitUntil(pros::Distance &p_distance, double p_target);

/**
 * Initial front_distance sensor reading, meant for the initialize function in main.cpp.
 */
extern double initialFront();

/**
 * Initial back_distance sensor reading, meant for the initialize function in main.cpp.
 */
extern double initialBack();

/**
 * Initial left_distance sensor reading, meant for the initialize function in main.cpp.
 */
extern double initialLeft();

/**
 * Initial right_distance sensor reading, meant for the initialize function in main.cpp.
 */
extern double initialRight();

double initialReading(pros::Distance &p_distance);

void distanceSensorReset();