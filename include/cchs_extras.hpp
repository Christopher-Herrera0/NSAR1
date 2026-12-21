#pragma once

void cascade_reset();
void brain_log();
void intake_antijam();
void stack_action();
void drive_to_distance(pros::Distance* distance_sensor, double target_in, int max_speed = 127);
void drive_to_distance_rear(pros::Distance* distance_sensor, double target_in, int max_speed);
void wait_until_ms(uint32_t t0, uint32_t ms);
bool drive_to_pickup(pros::Distance& front_sensor, double target_in, double max_travel_in, int max_speed, bool reverse, int timeout_ms = 2500);
void goal_dual_bias_diagnostic();
bool drive_to_stop(pros::Distance* s, double detect_in, int speed = 70,
                   bool reverse = false, double max_travel_in = 60,
                   int timeout_ms = 3000, double extra_in = 0);
void stack_action();
extern volatile bool cascade_resetting;
extern volatile bool intake_jammed;
extern volatile bool scoring_block;

