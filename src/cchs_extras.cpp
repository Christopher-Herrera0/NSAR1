#include "main.h"
#include "EZ-Template/api.hpp"

volatile bool cascade_resetting = false;
volatile bool intake_jammed = false;
volatile bool input_block = false;

void cascade_reset() {
    while (true) {
        if (master.get_digital_new_release(DIGITAL_RIGHT)) {
            cascade_resetting = true;
            lift.move_absolute(0, 127);
            wrist.move_absolute(0, 70);

            int timeout = 0;
            while (!((lift.get_position() < 5) && (lift.get_position() > -5) &&
                     (wrist.get_position() < 5) && (wrist.get_position() > -5)) &&
                   timeout < 1500) {
                pros::delay(2);
                timeout++;
            }
            printf("Cascade is reset.\n");
            cascade_resetting = false;
        }
        pros::delay(10);
    }
}

void brain_log(){

    while(true){
        //std::cout << "Efficiency: " << intake.get_efficiency() << std::endl;
        pros::delay(5000);
    }
}

void intake_antijam(){
    while (true){
        if (intake.get_efficiency() < 5){
            intake_jammed = true;
            intake.move_relative(-3000, 127);
            intake_jammed = false;
        }
        pros::delay(10);
    }
}

/**
 * Things that usually need to be tuned here are the scoringDistance, wristLength, and pincupHeight. Everything else depends on those
 * three variables and remain constant otherwise.
 */
//
void stack_action(){
    /**
     * Constants
     */

    // Ideal distance from goal to score in milimeters
    double scoringDistance = 90;

    // Distance of banshee edge furthest from wrist joint in milimeters
    double wristLength = 175;

    // The distance the robot needs to be in order for lift to rise without hitting stack in milimeters.
    double approachDistance = (scoringDistance + wristLength); 

    // Distance lift needs to raise to clear stack once banshee_distance stops reading the stack, in revolutions.
    double pincupHeight = 360;

    // Conversion from mm to inch.
    double mmInch = 0.0392701;

    // Distance reading from goal_distance minus the approachDistance of the robot in milimeters.
    double distanceTargetError;

    // Timer from when code starts. Used to print current goal_distance reading in an interval. Since the while (true) loops every 10ms,
    // every 100 increments represents 1 second.
    int stackActionTimer = 0;

    // Position in which wrist is perfectly horizontal in revolutions.
    double horizWrist = 800;

    // Distance from banshee_distance to the stack, set in code.
    double bansheeReading = 0;
    
    // Current position of lift, set in code.
    double currentPosition = 0;

    /**
     * Functions & code.
     */
    while (true){        
        stackActionTimer++;

        // Prints current distance being read every 5 seconds.
        if (stackActionTimer % 500 == 0){
            printf("Waiting for input. ");
            printf("Idle Distance: %d\n", goal_distance.get_distance());
        }

        if (master.get_digital_new_release(DIGITAL_DOWN)){
            /**
             * First the function disables driver controls and checks if the distance reading from goal_distance is within the parameters 
             * set up. In this case, it's 1000 milimeters. 
             * 
             * If the reading is greater than 1k milimeters, then the controller should rumble ". - ." to let the driver know it failed, 
             * usually because the distance reading is too far away. 
             * 
             * 1k milimeters is to ensure the robot is reading a goal, and not some far off wall.
             */
            input_block = true; // Disables driver controls.
            printf("Distance %d\n", goal_distance.get_distance()); // Spits to terminal for logging purposes.
            if ((goal_distance.get_distance() > 1000) || (goal_distance.get_distance() == 0)){

                master.rumble(". - ."); // Tells driver that stack is not in range.
                input_block = false; // Enables driver controls.
                printf("Not close enough...\n");

            } else {

                // Getting wrist horizontal
                wrist.move_absolute(horizWrist, 127);
                letFinish(wrist, horizWrist);
                
                // Approaching stack...
                printf("Approaching...\n");
                distanceTargetError = (goal_distance.get_distance() - approachDistance);
                chassis.pid_drive_set((-1 * (distanceTargetError * mmInch)), 127, true, false); 
                chassis.pid_wait();
                
                // Raising lift...
                printf("Raising...\n");
                bansheeReading = banshee_distance.get_distance(); 
                lift.move(127); 
                waitUntil(banshee_distance, bansheeReading);
                lift.move(0); 
                lift.move_relative(pincupHeight, 127);
                letFinish(lift, (lift.get_position() + pincupHeight));

                // Getting pin-cup over stack...
                chassis.pid_drive_set((-1 * (wristLength * mmInch)), 60, true, false);
                chassis.pid_wait();
                
                // Scoring motion
                printf("Scoring...\n");
                lift.move_relative((-1 * pincupHeight), 127);
                letFinish(lift, (-1 * pincupHeight));
                pros::delay(100); // Gives time to settle
                claw.move(-127); // Spit out pincup
                wrist.move_absolute(2000, 127); // Raises banshee to clear stacked pincup.
                letFinish(wrist, 2000);
                currentPosition = lift.get_position(); // Checks the current position of the lift
                lift.move_absolute((currentPosition + pincupHeight), 127); // Raises lift to clear stack.
                letFinish(lift, (currentPosition + pincupHeight));
                claw.move(0); // Stop spinning
                pros::delay(100); // Gives time to settle
                chassis.pid_drive_set((1 * (wristLength * mmInch)), 60, true, false); // Brings robot away from stack to lower lift
                chassis.pid_wait();

                // Cascade Reset Function Code
                printf("Reseting Cascade...\n");
                lift.move_absolute(0, 127);
                letFinish(lift, 0);
                wrist.move_absolute(0, 70);
                letFinish(wrist, 0);   
                input_block = false; // Enable driver controls
                printf("Done.\n");
            }
        }
        pros::delay(10);
    }
}

// Target Distances should be an integer in milimeters.
int distanceCheck(pros::Distance distance_sensor1, pros::Distance distance_sensor2, 
                        int targetDistance1, int targetDistance2){
    
    std::vector<pros::Device> distanceVector = pros::Device::get_all_devices(pros::DeviceType::distance);
    
    for (int a = 1; a < 4; a++){
        if (distance_sensor1.get_port() == distanceVector[a].get_port()){
            
        }
    }
    // Variables
    int timeout = 0;
    int total1 = 0;
    int total2 = 0;
    int reading1 = 0;
    int reading2 = 0;
    //

    for (int i = 0; i < 10; i++){
        total1 += distance_sensor1.get();
        total2 += distance_sensor2.get();
        pros::delay(10);
    }
    reading1 = total1 / 10;
    reading2 = total2 / 10;

    int error1 = reading1 - targetDistance1;
    int error2 = reading2 - targetDistance2;

    std::cout << "Error 1: " << error1 << std::endl;
    std::cout << "Error 2: " << error2 << std::endl;


    chassis.odom_pose_get();
    

    return error1, error2;
}

void diagnostics_logs(){
    /**
     * Info Bools
     */
    bool showMotorHeat = false;
    bool showMotorEfficiency = false;
    bool showMotorVelocity = false;
    bool showMotorCurrent = false;
    bool showHeading = false;
    bool showDistances = false;
    bool showOdomPos = false;
}

void letFinish(pros::Motor &p_motor, double p_target){
    while (p_motor.get_position() >= (p_target - 10) && (p_motor.get_position() <= (p_target + 10))){
        pros::delay(2);
    }
}

void letFinish(pros::MotorGroup &p_motorgroup, double p_target){
    while (p_motorgroup.get_position() >= (p_target - 10) && (p_motorgroup.get_position() <= (p_target + 10))){
        pros::delay(2);
    }
}

void waitUntil(pros::Distance &p_distance, double p_target){
    while ((p_distance.get_distance() >= p_target - 10) && (p_distance.get_distance() <= p_target + 10)){
        pros::delay(10);
    }
}

double initialReading(pros::Distance &p_distance){
    double p_total = 0;
    double reading = 0;
    double timeout = 0;
    for (int i = 0; i < 4; i++){
        reading = p_distance.get_distance();
        while (reading == 9999){
            pros::delay(2);
            reading = p_distance.get_distance();
            timeout++;
            if (timeout > 4){
                return 9999;
            }
        }
        p_total += reading;
    }
    p_total = (p_total / 5);
    return p_total;
}

void distanceSensorReset(){
    /**
     * Sensor Offsets
     * Distance from the sensor to the frame of the robot. Measured by placing robot against the wall and seeing sensor reading.
     */

    double i_front = 0;
    double i_back = 0;
    double i_left = 0;
    double i_right = 0;

    /**
     * Odometry Coordinates
     * These are the coordinates the code thinks the robot's at.
     * chassis.odom_pose_get(); returns 3 doubles: (x, y, theta)
     */

    double odom_x = chassis.odom_x_get();
    double odom_y = chassis.odom_y_get();
    double odom_theta = chassis.odom_theta_get();

    /**
     * Sensor Readings
     * Readings will be grabbed more than once and avg'd out to avoid weird readings.
     */

    double p_front;
    double p_back;
    double p_left;
    double p_right;

    /**
     * Incrementers for the loops to get avg's.
     */

    int incF = 0;
    int incB = 0;
    int incL = 0;
    int incR = 0;

    double mmInch = 0.0392701;

    while (incF < 2){
        p_front += front_distance.get_distance();
        incF++;
    }
    p_front = (p_front / incF) * mmInch;
    incF = 0;

    while (incB < 2){
        p_back += back_distance.get_distance();
        incB++;
    }
    p_back = (p_back / incB) * mmInch;
    incB = 0;

    while (incL < 2){
        p_left += left_distance.get_distance();
        incL++;
    }
    p_left = (p_left / incL) * mmInch;
    incL = 0;

    while (incR < 2){
        p_right += right_distance.get_distance();
        incR++;
    }
    p_right = (p_right / incR) * mmInch;
    incR = 0;

    /**
     * Working on the X axis first. 
     * >> First you gotta grab your heading
     * At whatever position, ideally: (odom_x == ((currentReading - offsetReading) * mmInch))
     * If that is false, you need to grab your current heading to figure out what distance sensors to check.
     * 
     */



}
