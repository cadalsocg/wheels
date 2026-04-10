#include "RP.h"
#include <iostream>
#include <stdlib.h>
#include <fstream>
#include <string>

using namespace std;

int main() {
    RP wheels;
    mraa_i2c_context fd = wheels.start_i2c_MaqueenPlus();

    int powerSetting;
    cout << "Enter the motor power setting: ";
    cin >> powerSetting;

    // Create a unique filename for each power setting
    string filename = "velocityData_" + to_string(powerSetting) + ".txt";
    ofstream fout;
    fout.open(filename);

    float timeStep = 0.01; // 10ms data capture loop as required
    float targetDistance = 60.0; // Drive for 60cm 
    
    float distL = 0.0, distR = 0.0;
    float prevDistL = 0.0, prevDistR = 0.0;
    float velocityL = 0.0, velocityR = 0.0;
    float currentTime = 0.0;
    
    if (fout.is_open()) {
        fout << "Time,DistL,DistR,VelocityL,VelocityR\n";
    }

    wheels.clearDistance(fd, rpLEFT);
    wheels.clearDistance(fd, rpRIGHT);
    
    cout << "Starting drive path..." << endl;
    
    // Command the motors to start (Ramp-up and Peak Velocity phase)
    wheels.motorControl(fd, rpLEFT, rpFORWARD, powerSetting);
    wheels.motorControl(fd, rpRIGHT, rpFORWARD, powerSetting);

    // PHASE 1: ACCELERATION & PEAK VELOCITY
    // Keep driving until the left wheel hits the target distance
    while (distL < targetDistance) {
        distL = wheels.getDistance(fd, rpLEFT);
        distR = wheels.getDistance(fd, rpRIGHT);

        velocityL = (distL - prevDistL) / timeStep;
        velocityR = (distR - prevDistR) / timeStep;

        prevDistL = distL;
        prevDistR = distR;

        if (fout.is_open()) {
            fout << currentTime << "," << distL << "," << distR << "," 
                 << velocityL << "," << velocityR << "\n";
        }
        
        currentTime += timeStep;
        wheels.RP_wait(timeStep); // Wait 10ms
    }

    // PHASE 2: DECELERATION (Ramp-Down)
    cout << "Target distance reached. Stopping motors and capturing deceleration..." << endl;
    
    // Command motors to stop
    wheels.motorControl(fd, rpBOTH, rpFORWARD, 0);

    // Capture data for an additional 1.5 seconds to record the wheels slowing down
    float stopTimeEnd = currentTime + 1.5; 
    
    while (currentTime < stopTimeEnd) {
        distL = wheels.getDistance(fd, rpLEFT);
        distR = wheels.getDistance(fd, rpRIGHT);

        velocityL = (distL - prevDistL) / timeStep;
        velocityR = (distR - prevDistR) / timeStep;

        prevDistL = distL;
        prevDistR = distR;

        if (fout.is_open()) {
            fout << currentTime << "," << distL << "," << distR << "," 
                 << velocityL << "," << velocityR << "\n";
        }
        
        currentTime += timeStep;
        wheels.RP_wait(timeStep); // Wait 10ms
    }

    fout.close();

    cout << "Data capture complete! Saved to " << filename << "\n";

    return 0;
}