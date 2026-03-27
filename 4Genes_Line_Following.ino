//**********************************************************************
//  Genes_Line_Following.ino
//   This is Gene's code for the line following challeng.
//*********************************************************************


/***********************************************************************
This sketch is modified code from 01_Basic_Line_Following.ino which is modeled after the Freenove
  04.2_Track_Car example

  Modify the blfChallenge routine later in this file to read the line
  sensors and set the motor speeds (run the challenge.

  Flow of Control (Very Simplified):

                           Power Up
                               |
                               V
                             Setup
                               |
                               V
                     Robot Initialization
                               |
                               V
                               +<----------.
                               |           |
                               V           |
                             Loop          |
                               |           |
                               V           |
                         r4aRobotUpdate    | Infinite loop
                               |           |
                               '-----------'

  Call stack:

    setup - Sketch entry point
        r4aRobotInit - Initialize the robot layer
        r4aRobotStart - Starts the initial delay followed by the challenge

    loop - main routine
        r4aRobotUpdate - Updates the robot layer
            glfChallenge - Perform the basic line following
                pcf8574.read - Read line sensors
                    _i2cBus->_read - R4A I2C layer read routine
                        r4aEsp32I2cBusRead - R4A ESP32 I2C interface
                            requestFrom - ESP32 I2C controller API
                            endTransmission - ESP32 I2C controller API
                robotMotorSetSpeeds - Control motors
                    motor*.speed - Select PWM value
                        bufferLedOnOff - Select one PWM value
                    pca9685.writeBufferedRegisters - Write the PWM values
                        r4aI2cBusWrite - R4A I2C layer write routine
                            _writeWithLock - Generic I2C write routine
                                r4aEsp32I2cBusWriteWithLock - R4A ESP32 I2C interface
                                    write - ESP32 I2C controller API
                                    endTransmission - ESP32 I2C controller API
                r4aRobotStop - Stops the robot

    Where is the code?

        libraries
            R4A_Robot
                Robot layer
            R4A_I2C
                PWM code for motors
            R4A_ESP32
                This example
                ESP32 I2C controller layer
**********************************************************************/

#include <stdint.h>
#include "4GenesLineFollowing.h"
#include "PositionLog.h"

//****************************************
// Sensor logging constants and types
//****************************************

const size_t sensorLogBufferSize = 32768;   // this is circular buffer size

enum SENSOR_LOG_TYPE
{
    SENSOR_LOG_TYPE_READING = 0,
};

typedef struct _SENSOR_LOG_ENTRY
{
    uint8_t _logType;
    uint8_t _pow2Length;
    uint32_t _readingCount;
    uint8_t _sensorValue;
    uint32_t _microSec;
} SENSOR_LOG_ENTRY;

typedef bool (*SENSOR_LOG_PRINT_ROUTINE)(SENSOR_LOG_ENTRY * logEntry, SENSOR_LOG_ENTRY * logNext);

// Forward declarations for sensor logging
bool sensorLogPrint(SENSOR_LOG_ENTRY * logEntry, SENSOR_LOG_ENTRY * logNext);

const SENSOR_LOG_PRINT_ROUTINE sensorLogPrintRoutine[] =
{
    sensorLogPrint,
};

// Sensor log buffer variables
uint8_t * sensorLogBuffer = nullptr;
volatile uint8_t * sensorLogBufHead = nullptr;
volatile uint8_t * sensorLogBufTail = nullptr;
uint32_t sensorReadingCount = 0;

// Sensor logging range control
uint32_t sensorLogStartCount = 80000;     // Start logging at this count (X)
uint32_t sensorLogEndCount = 200000;       // Stop logging and robot at this count (Y)

// Function declarations
void glfChallenge(R4A_ROBOT_CHALLENGE* object);
void glfInit(R4A_ROBOT_CHALLENGE* object);
void glfStart(R4A_ROBOT_CHALLENGE* object);
void glfStop(R4A_ROBOT_CHALLENGE* object);
bool haltingcondition(int PT1, int PT2, int PT3, int PT4, int PT5, int PT6);
void menuGlfStart(const struct _R4A_MENU_ENTRY* menuEntry, const char* command, Print* display);
//****************************************
// Constants
//****************************************

//****************************************
// Globals
//****************************************

uint32_t glfRunTime  = 0;         // Record the run time in milliseconds
uint32_t glfStartTime = 0;         // Time glf starts


// control how many logged positions to print
int  positions_to_print = 40;

//****************************************
// Locals
//****************************************

int glfTimeBefore = 0;  //Record each non-blocking time
int glfTimeCount = 0;   //Record the number of non-blocking times
int glfTimeFlag = 0;    //Record the blink time
int lastStripTime = 0; // Last time the strip was called




// The robotRunning routine calls this routine to actually perform
// the challenge.  This routine typically reads a sensor and may
// optionally adjust the motors based upon the sensor reading.  The
// routine then must return.  The robot layer will call this routine
// multiple times during the robot operation.

void glfChallenge(R4A_ROBOT_CHALLENGE* object)
{

    uint32_t currentMsec = millis();
    glfRunTime = currentMsec - glfStartTime;  // Update the global runtime

    // Check if sensor logging range limit reached
    if (sensorLogEndCount > 0 && sensorReadingCount >= sensorLogEndCount) {
        if (g_trace) {
            getSerialPort->printf("***** Sensor logging reached end count %lu, stopping robot.\r\n",
                sensorLogEndCount);
        }
        r4aRobotStop(&robot, millis());
        return;
    }

    // Read the line sensors
    seeTrack();
sensorReadingCountr
    // Check for halting condition
    if (haltingcondition(PT1, PT2, PT3, PT4, PT5, PT6)) {
        if (g_trace) {
            getSerialPort->printf("***** Halting condition met: PT1: %d, PT2: %d, PT3: %d PT4: %d, PT5: %d, PT6: %d.\r\n",
                PT1, PT2, PT3, PT4, PT5, PT6);
        }
        r4aRobotStop(&robot, millis());
        return;
    }

    // Execute action (which internally calls processState for latching)
    executeAction();
    lastStripTime = millis();

    return;
}

//*********************************************************************
// Entry point for the application

//*********************************************************************
// Initialize the sensor log buffer
bool sensorLogInit()
{
    SENSOR_LOG_ENTRY * logEntry;

    // Attempt to allocate the sensor log buffer
    if (sensorLogBuffer == nullptr)
        sensorLogBuffer = (uint8_t *)malloc(sensorLogBufferSize);

    if (sensorLogBuffer)
    {
        sensorReadingCount = 0;
        sensorLogBufTail = sensorLogBuffer;
        sensorLogBufHead = sensorLogBuffer;
        logEntry = (SENSOR_LOG_ENTRY *)sensorLogBuffer;
        memset(logEntry, 0, sizeof(*logEntry));
        return true;
    }
    return false;
}

//*********************************************************************
// Log sensor reading data
void glfLogSensorData(uint32_t readCount, uint8_t sensorValue)
{
    SENSOR_LOG_ENTRY * logEntry;
    SENSOR_LOG_ENTRY * logNext;
    uint8_t pow2Length = 5; // 2^5 = 32 bytes (enough for SENSOR_LOG_ENTRY)

    // Verify that logging is running
    if ((sensorLogBuffer == nullptr)   // No buffer
        || (sensorLogBufHead == nullptr)) // No head
        return;

    // Check if range-based logging is enabled (when sensorLogEndCount > 0)
    if (sensorLogEndCount > 0) {
        // Only log if within range [X, Y)
        if (sensorReadingCount < sensorLogStartCount || sensorReadingCount >= sensorLogEndCount) {
            sensorReadingCount++;  // Still increment the counter
            return;  // But don't log
        }
    }

    // Determine the next buffer location
    logEntry = (SENSOR_LOG_ENTRY *)sensorLogBufHead;
    if (pow2Length)
        logNext = (SENSOR_LOG_ENTRY *)((uint8_t *)logEntry + (1 << pow2Length));
    else
        logNext = logEntry;
    if (logNext >= (SENSOR_LOG_ENTRY *)&sensorLogBuffer[sensorLogBufferSize])
        logNext = (SENSOR_LOG_ENTRY *)sensorLogBuffer;

    // Verify that there is space in the buffer
    if (logNext == (SENSOR_LOG_ENTRY *)sensorLogBufTail)  // Buffer full
    {
        // Advance tail to overwrite oldest entry
        SENSOR_LOG_ENTRY * oldTail = (SENSOR_LOG_ENTRY *)sensorLogBufTail;
        SENSOR_LOG_ENTRY * newTail = (SENSOR_LOG_ENTRY *)((uint8_t *)oldTail + (1 << oldTail->_pow2Length));
        if (newTail >= (SENSOR_LOG_ENTRY *)&sensorLogBuffer[sensorLogBufferSize])
            newTail = (SENSOR_LOG_ENTRY *)sensorLogBuffer;
        sensorLogBufTail = (uint8_t *)newTail;
    }

    // Add an entry to the log buffer
    logEntry->_logType = SENSOR_LOG_TYPE_READING;
    logEntry->_pow2Length = pow2Length;
    logEntry->_readingCount = sensorReadingCount++;
    logEntry->_sensorValue = sensorValue;
    logEntry->_microSec = readCount;

    // Insert this entry into the log buffer
    sensorLogBufHead = (uint8_t *)logNext;
}

//*********************************************************************
// Print the sensor log entry
bool sensorLogPrint(SENSOR_LOG_ENTRY * logEntry, SENSOR_LOG_ENTRY * logNext)
{
    getSerialPort->printf("%lu, %d\r\n",
                  logEntry->_readingCount,
                  logEntry->_sensorValue);

    // Remove this entry from the log buffer
    sensorLogBufTail = (uint8_t *)logNext;

    // Successfully output the data
    return true;
}

//*********************************************************************
// Print sensor log data
bool sensorLogPrintData()
{
    SENSOR_LOG_ENTRY * logEntry;
    SENSOR_LOG_ENTRY * logNext;

    // Verify that logging is enabled
    if ((sensorLogBuffer == nullptr)       // No buffer
        || (sensorLogBufHead == nullptr)   // No head
        || (sensorLogBufTail == nullptr))  // No tail
    {
        return false;
    }

    // Determine if the buffer is empty
    if (sensorLogBufHead == sensorLogBufTail)   // Empty list
        return false;

    // Compute the location of the next log entry
    logEntry = (SENSOR_LOG_ENTRY *)sensorLogBufTail;
    if (logEntry->_pow2Length)
        logNext = (SENSOR_LOG_ENTRY *)((uint8_t *)logEntry + (1 << logEntry->_pow2Length));
    else
        logNext = logEntry;
    if (logNext >= (SENSOR_LOG_ENTRY *)&sensorLogBuffer[sensorLogBufferSize])
        logNext = (SENSOR_LOG_ENTRY *)sensorLogBuffer;

    // Print the log entry

    return sensorLogPrintRoutine[logEntry->_logType](logEntry, logNext);
}

//*********************************************************************
// Print a block of sensor log entries in one line
void sensorLogPrintBlock(size_t blockLength)
{
    SENSOR_LOG_ENTRY * logEntry;
    SENSOR_LOG_ENTRY * currentEntry;

    // Verify that logging is enabled
    if ((sensorLogBuffer == nullptr) || (sensorLogBufHead == nullptr) || (sensorLogBufTail == nullptr))
        return;

    // Check if buffer is empty
    if (sensorLogBufHead == sensorLogBufTail)
        return;

    // Get the first entry (at tail)
    logEntry = (SENSOR_LOG_ENTRY *)sensorLogBufTail;

    // Print the first position index
    getSerialPort->printf("%lu ", logEntry->_microSec);

    // Print blockLength positions
    currentEntry = logEntry;
    for (size_t i = 0; i < blockLength; i++) {
        // Check if we've caught up to head (no more entries)
        if ((uint8_t*)currentEntry == sensorLogBufHead)
            break;

        getSerialPort->printf("%d ", currentEntry->_sensorValue);

        // Move to next entry
        SENSOR_LOG_ENTRY * nextEntry;
        if (currentEntry->_pow2Length)
            nextEntry = (SENSOR_LOG_ENTRY *)((uint8_t *)currentEntry + (1 << currentEntry->_pow2Length));
        else
            nextEntry = currentEntry;
        if (nextEntry >= (SENSOR_LOG_ENTRY *)&sensorLogBuffer[sensorLogBufferSize])
            nextEntry = (SENSOR_LOG_ENTRY *)sensorLogBuffer;

        // Advance tail to remove this entry from buffer
        sensorLogBufTail = (uint8_t *)nextEntry;
        currentEntry = nextEntry;
    }

    getSerialPort->println();
}

//*********************************************************************
// The robotStart calls this routine before switching to the initial
// delay state.
void glfInit(R4A_ROBOT_CHALLENGE * object)
{
    challengeInit();

    // Initialize the log buffer
    glfPositionLogInit();

    // Initialize sensor logging
    if (!sensorLogInit())
    {
        getSerialPort->printf("WARNING: Failed to allocate sensor log buffer!\r\n");
    }
}

//*********************************************************************
// Start the line following
void glfStart(Print * display)
{
    static R4A_ROBOT_CHALLENGE basicLineFollowing =
    {
        glfChallenge,
        glfInit,
        glfStart,
        glfStop,
        "Gene's Line Following",
        600      // allow 10 minutes for the challenge
    };
    float voltage;

    // Verify the I2C bus configuration
    if (!pca9685Present)
    {
        display->printf("ERROR: PCA9685 (motors) not responding on I2C bus!\r\n");
        return;
    }
    if (!pcf8574Present)
    {
        display->printf("ERROR: PCF8574 (line sensor) not responding on I2C bus!\r\n");
        return;
    }

    // Only start the robot if the battery is on
    if (!robotCheckBatteryLevel())
    {
        voltage = READ_BATTERY_VOLTAGE(nullptr);
        display->printf("Battery: %f4.2V\r\n", voltage);
        display->println("WARNING: Battery voltage to run the robot!");
    }
    else
        // Start the robot challenge if the robot is not active
        r4aRobotStart(&robot,
                      &basicLineFollowing,
                      R4A_CHALLENGE_SEC_START_DELAY,
                      display);
}

//*********************************************************************
// The initial delay routine calls this routine just before calling
// the challenge routine for the first time.
void glfStart(R4A_ROBOT_CHALLENGE * object)
{
    challengeStart();
    positionLog.reset();
    lastStripTime = millis();
}

//*********************************************************************
// Start the line following
void glfStartMenu(const struct _R4A_MENU_ENTRY * menuEntry,
                  const char * command,
                  Print * display)
{
    glfStart(display);
}

//*********************************************************************
// The robot.stop routine calls this routine to stop the motors and
// perform any other actions.
void glfStop(R4A_ROBOT_CHALLENGE * object)
{
    // flush log printing before stopping
    #if GLF_ENABLE_POSITION_LOG_PRINTING
    positionLog.printDebugEntries(*getSerialPort, positions_to_print);
    #endif

    challengeStop();
}
