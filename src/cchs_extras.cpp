#include "main.h"
#include "EZ-Template/api.hpp"

volatile bool cascade_resetting = false;
volatile bool intake_jammed = false;
volatile bool scoring_block = false;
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

void stack_action(){
    // Constants
    double scoringDistance = 90; // Ideal distance from goal to score in milimeters.
    double wristLength = 175; // Distance of banshee edge furthest from wrist joint in milimeters
    // approachDistance is the distance the robot needs to be in order for lift to rise without hitting stack in milimeters.
    double approachDistance = (scoringDistance + wristLength); 
    double pincupHeight = 360; // Distance lift needs to raise to clear stack in revolutions.
    double mmInch = 0.0392701;
    double distanceTargetError = 0; // Grabbed from code
    int stackActionTimer = 0; // Modified in code.
    //

    while (true){        
        stackActionTimer++; // Incrementer 

        // Prints current distance being read every 5 seconds.
        if (stackActionTimer % 500 == 0){
            printf("Waiting for input. ");
            printf("Idle Distance: %d\n", goal_distance.get_distance());
        }

        if (master.get_digital_new_release(DIGITAL_DOWN)){

            input_block = true; // Disables driver controls.
            printf("Distance %d\n", goal_distance.get_distance()); // For logging purposes.

            if ((goal_distance.get_distance() > 1000) || (goal_distance.get_distance() == 0)){

                master.rumble(". - ."); // Tells driver that stack is not in range.
                input_block = false; // Enables driver controls.
                printf("Not close enough...\n");

            } else {
                // goal_distance is the sensor behind the plastic aligners
                // approachDistance is a constant, its the distance the sensor should be from the goal in order to score, plus the 
                // length of the banshee claw so that the lift can raise the necessary height without hitting anything vertically.
                distanceTargetError = (goal_distance.get_distance() - approachDistance);
                wrist.move_absolute(800, 127); // This needs to get the claw to be perfectly horizontal in order to score.

                // Loop to get the wrist within 10 revs of ideal horizontal scoring position.
                if (!(wrist.get_position() >= 790) && !(wrist.get_position() <= 810)){
                    pros::delay(10);
                }
                
                // Approaching stack...
                printf("Approaching...\n");

                // distanceTargetError is a dynamic variable, its how far the sensor is reading the goal minus the distance the sensor
                // needs to read to score. Multiplied by -1 because the robot moves backwards to score. mmInch is just the conversion 
                // rate from mm to inches.
                chassis.pid_drive_set((-1 * (distanceTargetError * mmInch)), 127, true, false); 
                chassis.pid_wait();
                
                // Raising lift...
                printf("Raising...\n");
                double bansheeReading = banshee_distance.get_distance(); // Gets current distance between banshee sensor and stack
                lift.move(127); // Reverse if necessary, not sure if pos or neg 127 makes lift go up.

                while (!(banshee_distance.get_distance() >= bansheeReading - 10) && !(banshee_distance.get_distance() <= bansheeReading + 10)){
                    // Idea here is to get a reading from the banshee sensor that indicates it has finally cleared the top of the stack.
                    // As soon as the most recent reading is outside +/- 10mm of initial bansheeReading, loop breaks.
                    // Until loop breaks, lift continues rising at 127 velocity.
                    pros::delay(10);
                }

                lift.move(0); 
                double currentPosition = lift.get_position();
                // pincupHeight is the additional height the lift needs to go once it clears the stack in order to place the pincup on top.
                lift.move_relative(pincupHeight, 127); // Raises lift to clear stack

                while (!(lift.get_position() >= currentPosition - 10) && !(lift.get_position() <= currentPosition + 10)){
                    // Loops to get lift into acceptable parameters...
                    pros::delay(10);
                }

                // Getting pin-cup over stack...
                // Moves the robot a little more backwards by the length of the banshee in order to get over the stack.
                chassis.pid_drive_set((-1 * (wristLength * mmInch)), 60, true, false);
                chassis.pid_wait();
                
                // Scoring motion
                printf("Scoring...\n");
                // Lowers the lift in order to place the cup on to the stack.
                lift.move_relative((-1 * pincupHeight), 127);

                while (!(lift.get_position() >= (-1 * pincupHeight) - 10) && !(lift.get_position() <= (-1 * pincupHeight) + 10)){
                    pros::delay(10);
                }

                pros::delay(100); // Gives time to settle
                claw.move(-127); // Spit out pincup
                wrist.move_absolute(2000, 127); // Raises banshee to clear stacked pincup.

                while (!(wrist.get_position() >= 1990) && !(wrist.get_position() <= 2010)){
                    pros::delay(10);
                }

                currentPosition = lift.get_position(); // Checks the current position of the lift in order to know how much it needs to lift up by.
                lift.move_relative(pincupHeight, 127); // Raises lift to clear stack.

                while(!(lift.get_position() >= (currentPosition + pincupHeight) - 10) && !(lift.get_position() <= (currentPosition+ pincupHeight) + 10)){
                    pros::delay(10);
                }

                claw.move(0); // Stop spinning
                pros::delay(100); // Gives time to settle
                chassis.pid_drive_set((1 * (wristLength * mmInch)), 60, true, false); // Brings robot away from stack to lower lift
                chassis.pid_wait();

                // Cascade Reset Function Code
                printf("Reseting Cascade...\n");
                lift.move_absolute(0, 127);

                while (!(lift.get_position() >= -10) && !(lift.get_position() <= 10)){
                    pros::delay(10);
                }

                wrist.move_absolute(0, 70);

                while (!(wrist.get_position() >= -10) && !(wrist.get_position() <= 10)){
                    pros::delay(10);
                }
                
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
    /*
    What is being checked for:
        Motor heat
        Motor efficiency
        Motor velocity
        IMU heading
        Distance sensor readings
        Motor current
    */
}