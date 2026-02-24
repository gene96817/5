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


// Constants
#define NUM_PT1_STATES 8
#define NUM_PT2_STATES 8
#define NUM_STATES (NUM_PT1_STATES * NUM_PT2_STATES)

// Global variables (since we're using C)
static int g_speed = 0;
static int g_direction = 0;
static String g_comment = "No action taken";

// static bool g_trace = true; // Enable tracing by default
// Forward declarations


// Define the state table as a global constant array
static const StateAction g_stateTable[NUM_STATES] = {

  // PT2=0: Actions for PT1=0 to PT1=7
  { 14, 0, "Lost the track, watch for the line" },    // PT1=0  Need a find track action
  { 10, 120, "Recenter, too far right" },          // PT1=1
  { 10, 0, "Stay on track, found track again" },      // PT1=2
  { 10, 160, "Missed right turn" },                // PT1=3
  { 10, -120, "Recenter, too far left" },        // PT1=4
  { 12, 30, "Re-centering from a fork" },         // PT1=5
  { 10, -160, "Sharp left turn" },                 // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=1: Actions for PT1=0 to PT1=7
  { 10, 40, "Lost track, drift right" },          // PT1=0
  { 6, 160, "Recenter, too far right" },          // PT1=1
  { 10,  0, "Steady, stay centered" },            // PT1=2
  { 16, 160, "Missed right turn" },                // PT1=3
  { 12, -90, "Recenter with left drift" },        // PT1=4
  { 12, 30, "Re-centering from a fork" },         // PT1=5
  { 10, -160, "Left turn" },                       // PT1=6
  { 6, 170, "Halting condition?" },                 // PT1=7

  // PT2=2: Actions for PT1=0 to PT1=7
  { 14, 0, "Lost track, watch of the line" },      // PT1=0
  { 6, 160, "Recenter forward motion" },           // PT1=1
  { 6, 0, "Now centered"  },                      // PT1=2
  { 10, 160, "Missed right turn" },                // PT1=3
  { 12, 30, "Re-centering from a fork" },         // PT1=5
  { 8, -160, "Left turn turn" },                  // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=3: Actions for PT1=0 to PT1=7
  { 8, 180, "Lost track, backup" },              // PT1=0
  { 16, 90, "Need more right, right turn" },          // PT1=1
  { 10, 0, "Now centered" },                      // PT1=2
  { 10, 160, "Need more right, right turn" },       // PT1=3
  { 12, -90, "Need more right, right turn" },        // PT1=4
  { 12, 30, "Re-centering from a fork" },         // PT1=5
  { 10, -160, "Too much right, Left turn" },      // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=4: Actions for PT1=0 to PT1=7
  { 10, 40, "Lost track more left" },        // PT1=0
  { 12, 90, "Recenter forward motion" },         // PT1=1
  { 10, 0, "Now centered" },                   // PT1=2
  { 10, 160, "Missed right turn" },               // PT1=3
  { 8, -120, "Recenter with left drift" },       // PT1=4
  { 6, 30, "Re-centering from a fork" },         // PT1=5
  { 10, -160, "Sharp right turn" },                 // PT1=6
  { 6, -165, "Halting condition?" },                 // PT1=7

  // PT2=5: Actions for PT1=0 toPT1=7
  { 8, 180, "Lost track, backup" },                     // PT1=0
  { 12, 90, "Recenter forward motion" },         // PT1=1
  { 10, 0, "Now centered" },                    // PT1=2
  { 10, 160, "Missed right turn" },               // PT1=3
  { 12, -90, "Recenter with left drift" },       // PT1=4
  { 10, 45, "Re-centering from a fork" },         // PT1=5
  { 10, -160, "Sharp left turn" },                 // PT1=6
  { 6, 0, "Halting condition?" },                 // PT1=7

  // PT2=6: Special halt detection states. PT1=0..6 are false detections, PT1=7 is the actual stop.
  { 8, 180, "Lost track, backup" },                // PT1=0
  { 12, 90, "Over corrected, right to center car" },    // PT1=1
  { 10, 0, "Now centered"  },                          // PT1=2
  { 16, 160, "Too much left, turn right" },             // PT1=3
  { 8, -90, "Not enough left, turn left" },            // PT1=4
  { 12, 30, "False detection of halt, keep going" },    // PT1=5
  { 8, -165, "Left turn" },                            // PT1=6
  { 6, -160, "Incomplete left turn, more left turn" },     // PT1=7

  // PT2=7: Actions for PT1=0 to PT1=7
  { 8, 180, "Lost track, false error? " },               // PT1=0
  { 18, 90, "Recenter forward motion" },          // PT1=1
  { 10, 0, "Now centered" },                     // PT1=2
  { 18, 160, "Missed right turn" },                // PT1=3
  { 18, -90, "Recenter with left drift" },        // PT1=4
  { 12, 30, "Re-centering from a fork" },         // PT1=5
  { 18, -160, "Sharp left turn" },                 // PT1=6
  { 8, 0, "Halting condition?" },                 // PT1=7

};

// Implementation of executeAction
void executeAction(const StateAction* action) {
// if (g_trace) {Serial.println("executeAction called");}
    // g_speed = action->speed * inchderate;
    g_speed = action->speed * inchderate; // Use the speed directly from the action
    g_direction = action->direction;
    g_comment = action->comment; //Update the global comment
    // Call your motor control function here

    SetMotor(g_speed, g_direction, g_comment);
    // Serial.printf("SetMotor returned using derate %f, speed %d, direction %d, comment %s \r\n",
    //         inchderate, g_speed, g_direction, g_comment.c_str());
    // Serial.printf("SetMotor returned using speed %d, direction %d, comment %s \r\n",
    //           g_speed, g_direction, g_comment.c_str());
}


void processState(int PT1, int PT2) {
    // retrieve action from state


    // Validate index range
  if (PT1 < 0 || PT1 >= NUM_PT1_STATES || PT2 < 0 || PT2 >= NUM_PT2_STATES) {
    char errorMsg[100];
    sprintf(errorMsg, "Error: PT1=%d, PT2=%d out of range", PT1, PT2);
    getSerialPort->println(errorMsg);
    return;
  }

  // Compute state index and retrieve state action
  int stateIndex = PT2 * NUM_PT1_STATES + PT1;

  // Save or use Latched7StateIndex
  if (Latched7) {
    stateIndex = Latched7StateIndex;
  } else {
      // clear Latched7StateIndex when PT0 is not 7
    Latched7StateIndex = stateIndex;
  }

  // Save or use Latched0StateIndex
  if (Latched0) {
      //  calculate latched state
    switch (PT1) {
      case 2:
        Latched0StateIndex = 2 * NUM_PT1_STATES + 2;
        break;
      case 1:
        Latched0StateIndex = 1 * NUM_PT1_STATES + 1;
        break;
      case 3:
        Latched0StateIndex = 3 * NUM_PT1_STATES + 3;
        break;
      case 4:
        Latched0StateIndex = 4 * NUM_PT1_STATES + 4;
        break;
      case 6:
        Latched0StateIndex = 6 * NUM_PT1_STATES + 6;
        break;
    }
      stateIndex = Latched0StateIndex;
  } else {   //clear the Latcched0StateIndex
    Latched0StateIndex = stateIndex;
  }



  const StateAction* action = &g_stateTable[stateIndex];

  // Debug/tracing output
  if (g_trace) {
    char traceMsg[200];
    sprintf(traceMsg,
            "State Processed: PT1=%d, PT2=%d, StateIndex=%d | "
            "Action: Speed=%d, Direction=%d, Comment: %s",
            PT1, PT2, stateIndex,
            action->speed, action->direction, action->comment);
    getSerialPort->println(traceMsg);
  }


  // Execute the action
  executeAction(action);
}



// Initialize function (call this in setup())
void initializeStateMachine(int initialSpeed, int initialDirection) {
	getSerialPort->println("Running initializeStateMachine \n\r");
  g_speed = initialSpeed;
  g_direction = initialDirection;
  SetMotor(g_speed, g_direction, "initial Speed and Direction");
}

// Halting condition function
bool haltingcondition(int PT1, int PT2, int PT3, int PT4, int PT5, int PT6) {
    // Stop if all sensors see black (value 7) and Latched7 is false
    return (PT1 == 7 && PT2 == 7 && PT3 == 7 &&
        PT4 == 7 && PT5 ==7 && PT6 ==7 && !Latched7);
}