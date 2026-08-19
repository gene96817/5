//This file contains code to read the three IR sensors and
// saves the latest readings in a circular buffer.

// The two latest states are used to determine direction of travel.
// The last 3 to 6 states are used to determine if the robot encounters the stoping condition.


// Function declaration for external sensor reading

void getLineSensors();
int seeTrack();

volatile int PT0 = 0;                                               // Initial lineSensors reading
volatile int PT1 = 0, PT2 = 0;
int PT3 = 0, PT4 = 0, PT5 = 0, PT6 = 0;  // External declarations for PT1 to PT5

// extern int PW0, PW1;  //  Previous reading for PT1, not used in the current logic
extern volatile int positionCounter;  // Global position counter from PositionLog
extern uint32_t sensorReadingCount;  // Sensor reading counter
extern uint32_t sensorLogStartCount;  // Start logging at this count
extern volatile bool DebugMsgFlag;  // Debug message flag from PositionLog
extern volatile char DebugMsg[100];  // Debug message buffer from PositionLog
extern uint32_t sensorLogEndCount;    // Stop logging at this count
extern volatile int headPointer;  // Points to position for storing next entry
extern volatile int tailPointer;  // Points to position of oldest valid entry
int oldP1 = 0, oldP2 = 0;  // Store previous PT1 and PT2 values when PT0 is 7 and PT1 is not 7
bool Latched7 = false;  // Flag to indicate when condition is detected
int Latched7StateIndex = 0;  // Store stateIndex when Latched7 is set
bool Latched0 = false;  // Flag to indicate when PT0=0 condition is detected
int Latched0StateIndex = 0;  // Store stateIndex when Latched0 is set
int count7s = 0;             // initialize to 0
bool turningCW = false;
bool turningCCW = false;




void getLineSensors() {
  // Read the line sensors
  pcf8574.read(&lineSensors);

  lineSensors &= 7;  // Keep only the lowest 3 bits

  // Lookup table for 3-bit reversal
  const uint8_t reverse_lookup[8] = { 0, 4, 2, 6, 1, 5, 3, 7 };
  lineSensors = reverse_lookup[lineSensors];

  // Multi-state history array: rows for each PT state, columns for history depth
  PT0 = lineSensors;
    positionCounter = positionCounter + 1;  // Increment position counter

    // Push history before processing states
     PT6 = PT5;
     PT5 = PT4;
     PT4 = PT3;
     PT3 = PT2;
     PT2 = PT1;
     PT1 = PT0;

    // Push the positionCounter and PT0 into the circular buffer for logging

        glfLogPositionData(positionCounter, PT0);

	// count number of sequential 7s
    if (PT1 == 7) {           // reset count7s everytime position is not 7
       count7s++;
        // DEBUG_PRINTF("210 7s detected %lu count7s=%d\r\n", glfRunTime, count7s);
    } else {
        count7s = 0;
      //  DEBUG_PRINTF("211 Sequential 7s not detected, reset count7s\r\n");
    }

    // detect turningCW, end of 7s clears turning condition
    if (PT1 == 7 && PT2 == 3) {
        turningCW = true;
       // DEBUG_PRINTF("200 Turning CW %lu\r\n", glfRunTime);
    } else {if (PT1 != 7) turningCW = false;}

    // detect turningCCW, end of 7s clears turning condition
    if (PT1 == 7 && PT2 == 6) {
        turningCCW = true;
        // DEBUG_PRINTF("201 Turning CCW %lu\r\n", glfRunTime);
    } else {if (PT1 != 7) turningCCW = false;}

    if (count7s >= TriggerSensitivity) {
        if (!HaltingTrigger) {
            // Attempt to set or extend trigger; log 9 only if successful (newly set or extended)
            if (setPositionLogTrigger(401)) {
                // DEBUG_PRINTF("011 7s trigger sensitivity %d\r\n", TriggerSensitivity);
                glfLogPositionData(positionCounter, 9);    // mark 7s trigger event in glfLogPositionData
            }
        }
    }


// test trace message
//    DebugMsgFlag = true;
//    sprintf((char*)DebugMsg, "Just read Position %d: PT1=%d\r\n", position_counter, PT1);

}

#define gLF_DEBUG_STATES 1  // Set to 1 to enable debug output for sensor states

// Global variables

//  seeTrack function
int seeTrack() {
  getLineSensors();
  return PT1;
}

