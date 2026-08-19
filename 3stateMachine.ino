/****************************************
 * This file provides the functions for moving one increment.
 * The intention is for higher-level control to make a series of
 * moves to follow a line.
 *
 * The functions included:
 *   - MOVE
 *   - stateTable: Retrieve decision of how to move
 *   - MoveMotor: The command to the motors to make a move
 ****************************************/


#include <array>
#include <functional>
#include "4GenesLineFollowing.h"
#include "PositionLog.h"

// Constants
#define NUM_PT1_STATES 8
#define NUM_PT2_STATES 8
#define NUM_STATES (NUM_PT1_STATES * NUM_PT2_STATES)

// Global variables (since we're using C)
static int g_speed = 0;
static int g_direction = 0;
static String g_comment = "No action taken";

//   static bool g_trace = true; // Enable tracing by default
// Forward declarations


// Define the state table as a global constant array
static const StateAction g_stateTable[NUM_STATES] = {

  // PT2=0: Actions for PT1=0 to PT1=7
  { 6, 0, "Lost the track, watch for the line" },    // PT1=0  Need a find track action
  { 6, 40, "Recenter, too far left" },          // PT1=1
  { 6, 0, "Stay on track, found track again" },      // PT1=2
  { 6, 160, "Missed right turn" },                // PT1=3
  { 6, -105, "Recenter, too far left" },        // PT1=4
  { 6, 0, "Can't decide" },         // PT1=5
  { 6, -160, "Sharp left turn" },                 // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=1: Actions for PT1=0 to PT1=7
  { 6, 100, "Lost track, drift right" },          // PT1=0
  { 6, 130, "Recenter, too far left" },          // PT1=1
  { 6,  150, "Steady, stay centered" },            // PT1=2
  { 6, 170, "Missed right turn" },                // PT1=3
  { 6, -105, "Recenter with left drift" },        // PT1=4
  { 6, -100, "Re-centering from a fork" },         // PT1=5
  { 6, -160, "Left turn" },                       // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=2: Actions for PT1=0 to PT1=7
  { 6, 0, "Lost track, watch of the line" },      // PT1=0
  { 6, 140, "Recenter forward motion" },           // PT1=1
  { 6, 0, "Now centered"  },                      // PT1=2
  { 6, 170, "Missed right turn" },                // PT1=3
  { 6, -105, "Recenter with left drift" },        // PT1=4
  { 6, 0, "Can't decide" },         // PT1=5
  { 6, -150, "Left turn" },                  // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=3: Actions for PT1=0 to PT1=7
  { 6, 0, "Lost track, backup" },              // PT1=0
  { 6, 175, "Need more right, right turn" },          // PT1=1
  { 6, 0, "Now centered" },                      // PT1=2
  { 6, 140, "Need more right, right turn" },       // PT1=3
  { 6, -105, "Need more right, right turn" },        // PT1=4
  { 6, -100, "Re-centering from a fork" },         // PT1=5
  { 6, -160, "Too much right, Left turn" },      // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=4: Actions for PT1=0 to PT1=7
  { 6, 0, "Lost track more left" },        // PT1=0
  { 6, 105, "Recenter forward motion" },         // PT1=1
  { 6, 0, "Now centered" },                   // PT1=2
  { 6, 160, "Missed right turn" },               // PT1=3
  { 6, -120, "Recenter with left drift" },       // PT1=4
  { 6, 100, "Re-centering from a fork" },         // PT1=5
  { 6, -160, "Sharp right turn" },                 // PT1=6
  { 6, -0, "Halting condition?" },                 // PT1=7

  // PT2=5: Actions for PT1=0 toPT1=7
  { 6, 0, "Lost track, backup" },                     // PT1=0
  { 6, 105, "Recenter forward motion" },         // PT1=1
  { 6, 0, "Now centered" },                    // PT1=2
  { 6, 160, "Missed right turn" },               // PT1=3
  { 6, -105, "Recenter with left drift" },       // PT1=4
  { 6, 0, "Can't decide" },         // PT1=5
  { 6, -160, "Sharp left turn" },                 // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=6: Special halt detection states. PT1=0..6 are false detections, PT1=7 is the actual stop.
  { 6, 0, "Lost track, backup" },                // PT1=0
  { 6, 105, "Over corrected, right to center car" },    // PT1=1
  { 6, 0, "Now centered"  },                          // PT1=2
  { 6, 160, "Too much left, turn right" },             // PT1=3
  { 6, -105, "Not enough left, turn left" },            // PT1=4
  { 6, 100, "False detection of halt, keep going" },    // PT1=5
  { 6, -150, "Left turn" },                            // PT1=6
  { 6, -0, "Incomplete left turn, more left turn" },     // PT1=7

  // PT2=7: Actions for PT1=0 to PT1=7
  { 6, 0, "Lost track, false error? " },               // PT1=0
  { 6, 105, "Recenter forward motion" },          // PT1=1
  { 6, 0, "Now centered" },                     // PT1=2
  { 6, 160, "Missed right turn" },                // PT1=3
  { 6, -105, "Recenter with left drift" },        // PT1=4
  { 6, 0, "Cant decide" },         // PT1=5
  { 6, -160, "Sharp left turn" },                 // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

};

// Implementation of executeAction
void executeAction() {
    // First, process state with latching logic using global PT1 and PT2
    int stateIndex = processState(PT1, PT2);

    // Get the action from the state table
    const StateAction* action = &g_stateTable[stateIndex];

    // Extract speed, direction, and comment from the action
    // this is the normal table values, which may be overridden by turning conditions below
    g_speed = action->speed; // Use the speed directly from the action
    g_direction = action->direction;
    g_comment = action->comment; //Update the global comment

    //override table for turns in progress
    /*
    if (turningCW) {
        g_direction = 140;
        g_comment = "Turning CW";
        DEBUG_PRINTF("Turning %s\r\n", "CW");
    } else if (turningCCW) {
        g_direction = -140;
        g_comment = "Turning CCW";
        DEBUG_PRINTF("Turning %s\r\n", "CCW");
    }
    */

    // Call motor control function
    SetMotor(g_speed, g_direction, g_comment);
}



// Process state with latching logic - returns the stateIndex to use
int processState(int PT1, int PT2) {
    // Validate index range
    if (PT1 < 0 || PT1 >= NUM_PT1_STATES || PT2 < 0 || PT2 >= NUM_PT2_STATES) {
        DEBUG_PRINTF("Error: PT1=%d, PT2=%d out of range\r\n", PT1, PT2);
        return 0; // Return default state index
    }

    // Compute state index
    int stateIndex = PT2 * NUM_PT1_STATES + PT1;

    // Use Latched7StateIndex if Latched7 is active
    if (Latched7) {
        stateIndex = Latched7StateIndex;
    }

    // Use Latched0StateIndex if Latched0 is active
    if (Latched0) {
        stateIndex = Latched0StateIndex;
    }


    // Debug/tracing output -- default is no trace
    if (g_trace) {
        char traceMsg[400];
        sprintf(traceMsg,
                "State Processed: PT1=%d, PT2=%d, StateIndex=%d",
                PT1, PT2, stateIndex);
        DEBUG_PRINTF("%s\r\n", traceMsg);
   }

    return stateIndex;
}



// Initialize function (call this in setup())
void initializeStateMachine(int initialSpeed, int initialDirection) {
	// getSerialPort->println("Running initializeStateMachine \n\r");
    DEBUG_PRINTF("700 Running initializeStateMachine \n\r");
  g_speed = initialSpeed;
  g_direction = initialDirection;
  SetMotor(g_speed, g_direction, "initial Speed and Direction");
}

// Halting condition function
   bool haltingcondition() {

    // Stop if all sensors see black (value 7) and Latched7 is false
     if (count7s > 400) {
         if (!HaltingTrigger) {
             DEBUG_PRINTF("701 Halting condition detected count7s=%d\r\n", count7s);
             // set trigger to capture 350 post-halt samples, then stop
             HaltingTrigger = true;
             setPositionLogTrigger(350);
         }
         return (PT1 == 7 && PT2 == 7 && PT3 == 7 &&
             PT4 == 7 && PT5 == 7 && PT6 == 7 && !Latched7);
     }
     else {return false;}
}