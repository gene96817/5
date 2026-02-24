//This file contains code to read the three IR sensors and
// saves the latest readings in a circular buffer.

// The two latest states are used to determine direction of travel.
// The last 3 to 6 states are used to determine if the robot encounters the stoping condition.


// delete NUM_xxx.... old code from ring buffer
// Function declaration for external sensor reading
static constexpr int NUM_HISTORY = 6;   // Number of historical states to track (PT1 - PT6)
static constexpr int NUM_READINGS = 5;  // Depth of history (last 5 readings for each state)
                                        // NUM_READINGS is to help with debugging.
                                        // Eventually this will be eliminated.
void pushHistory(int value);
int seeTrack();


int PT0 = 0;                                               // Initial lineSensors reading
int PT1 = 0, PT2 = 0, PT3 = 0, PT4 = 0, PT5 = 0, PT6 = 0;  // External declarations for PT1 to PT5

// extern int PW0, PW1;  //  Previous reading for PT1, not used in the current logic
extern int position_counter;  // Global position counter from PositionLog
int oldP1 = 0, oldP2 = 0;  // Store previous PT1 and PT2 values when PT0 is 7 and PT1 is not 7
bool Latched7 = false;  // Flag to indicate when condition is detected
int Latched7StateIndex = 0;  // Store stateIndex when Latched7 is set
bool Latched0 = false;  // Flag to indicate when PT0=0 condition is detected
int Latched0StateIndex = 0;  // Store stateIndex when Latched0 is set


void getLineSensors() {
  // Read the line sensors
  pcf8574.read(&lineSensors);

  lineSensors &= 7;  // Keep only the lowest 3 bits

  // Lookup table for 3-bit reversal
  const uint8_t reverse_lookup[8] = { 0, 4, 2, 6, 1, 5, 3, 7 };
  lineSensors = reverse_lookup[lineSensors];


  // Multi-state history array: rows for each PT state, columns for history depth
  PT0 = lineSensors;
    position_counter++;  // Increment position counter

    // Push the position_counter and PT0 into the circular buffer
    if (GLF_ENABLE_POSITION_LOGGING) {
        if (GLF_LOG_START_INDEX <= position_counter) {
        glfLogSensorData(position_counter, PT0);
        }}
    if (GLF_ENABLE_POSITION_LOG_PRINTING) {
        	if ((position_counter - GLF_LOG_START_INDEX) % GLF_LOG_BLOCK_LENGTH == 0) {
            sensorLogPrintBlock(GLF_LOG_BLOCK_LENGTH);
    }}

    // Set Latched7 when PT0 and PT1 are both 7
    if (PT0 == 7 && PT1 == 7) {
        Latched7 = true;
        getSerialPort->printf("@ Index %d Latched7 set with Latched7StateIndex %d\r\n", position_counter, Latched7StateIndex);
    }

  // Clear Latched7 when PT0 is not 7 and PT1 is 7
  if (PT0 != 7 && PT1 == 7) {
    Latched7 = false;
      getSerialPort->printf("@ Index %d Latched7 cleared by PT0 = %d\r\n", position_counter, PT0);
  }

  // Set Latched0 when PT0 is 0 and PT1 is not 0
    // line disappeared from view
  if (PT0 == 0 && PT1 != 0) {
    Latched0 = true;
    getSerialPort->printf("@ Index %d Latched0 set with Latched0StateIndex %d\r\n", position_counter, Latched0StateIndex);
  }

  // Clear Latched0 when PT0 is not 0 and PT1 is 0
    // Line came back into view
  if (PT0 != 0 && PT1 == 0) {
    Latched0 = false;
    getSerialPort->printf("@ Index %d Latched0 cleared by PT0 = %d\r\n", position_counter, PT0);
  }



// test trace message
    if (debugPrint && dbgJust)
        debugPrint->printf("Just read Position %d: PT0=%d\r\n", position_counter, PT0);

}

#define gLF_DEBUG_STATES 0  // Set to 1 to enable debug output for sensor states

// Global variables

// Add new value
void pushHistory(int value) {
  // Serial.printf("***** pushHistory called with PT0: %d\r\n", value);
  PT6 = PT5;
  PT5 = PT4;
  PT4 = PT3;
  PT3 = PT2;
  PT2 = PT1;
  PT1 = PT0;
/**************
if (g_trace) {
      Serial.printf("1-73 seq %d, Pos PT1: %d, PT2: %d, PT3: %d, PT4: %d, PT5: %d, PT6: %d\r\n",
                position_counter, PT1, PT2, PT3, PT4, PT5, PT6);
  }
*************/
}


//  seeTrack function
int seeTrack() {

    if (pcf8574.read(&lineSensors) == false) {
        getSerialPort->println("Error reading sensors");     // report error if read fails
        return -1;                                   // should this be "return true"?
    };


  getLineSensors();
  return PT1;
}

