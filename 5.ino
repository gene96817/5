/**********************************************************************
  5.ino

  Sample sketch supports telnet access to menus and parameters

  Menus
  -----

  The list of menus are found in menuTable at the end of the Menu.ino
  module.  The table contains the menu address and number of entries in
  the menu.  The values in the MENU_TABLE_INDEX enum found above the menus
  must match the order of the menus to properly display the menus.

  Each of the menus above the menu table contain a command, a routine and
  parameter to process the command.  When the routine is nullptr, the
  parameter one of the values from MENU_TABLE_INDEX indicating which menu
  to display.

  The rest of the entries in the menu provide data on how to display the
  help text for the command.  By default the menu is displayed with the
  command on the left followed by a colon followed by the help text.  The
  help text is aligned so that it starts in the same column for each
  command.  There are currently two uses for the help routine, both of
  which display additional text:

  1.  Common code elimination such as displaying a boolean value following
      the help text
  2.  Display additional text following the command, in this case the
      align values need to be adjusted for the menu

  Parameters
  ----------

  The parameters are listed in the Parameters.h file.  The nvmParameters
  table contains the address of the variable containing the parameter,
  the variable type, minimum and maximum values for type checking and the
  default value for the variable.  The call to r4aEsp32NvmGetParameters
  in the setup routine loads the variables with the values found in the
  parameter file.  If the file does not exist, the default values are
  used and the parameter files is created.

  Parameters are stored as a file in the spiffs (Serial Peripheral
  Interface (SPI) Flash File System) partition of flash, also known as
  non-volatile memory (NVM).  The "p" command in the debug menu is able
  to display the partitions.

  Parameters may be set and displayed using the nvm menu.  This menu also
  supports manipulating files in the spiffs partition (display, copy,
  rename, delete and download).

  NTP
  ---

  This example also includes the Network Time Protocol (NTP) support.  A
  call to r4aNtpSetup in setup establishes the NTP client and the call
  to r4aNtpUpdate in loop updates the time.

  Debugging
  ---------

  Debugging is generally done using serial output.  Calls to Serial.print*
  functions are always built into the final flash image.  The Arduino CLI
  and IDE provide a "Debug Level" to control which log_* functions are
  included into a debugging flash image.  The log_* routines are great for
  initial debugging but are usually compiled out for the final flash.  For
  the final flash image it is best to use debug variables to enable/disable
  debugging of sections of the code and Serial.print* functions to display
  the debug output.

  Memory Use and Debugging
  ------------------------

  Set the MallocMax parameter to the largest size that is allocated from
  the heap in RAM.  Larger size chunks are instead allocated from PSRAM
  (SPI RAM device).  The default value is 128 bytes.

  Use r4aMalloc to allocate memory with a unique text value describing
  how the memory is being used.  Use the same text value when calling
  r4aFree to return that block of memory to the heap.  Set r4aMallocDebug
  parameter to true to display the allocation address, size and text on
  the serial port.

  User Line Following
  -------------------

  The menu contains the "ulf" command to invoke user line following.  Add
  code to the ulfChallenge routine in the User_Line_Following.ino file.
  The routine ulfChallenge is called within an infinite loop during robot
  operation.  As such, the added code should be straight line code (no
  loops).  State variables may be used to indicate what to do on the next
  time through the routine.

  Simple circular buffer for printing
debugQueuePush() - Adds messages from any core
debugQueuePrint() - Prints from Core 0 loop
DEBUG_PRINTF() - Macro that works like printf

Same format as printf
DEBUG_PRINTF("Turning %s\r\n", "CW");
DEBUG_PRINTF("Speed=%d, Dir=%d\r\n", speed, direction);

**********************************************************************/

//****************************************
// Includes
//****************************************

#include <R4A_Freenove_4WD_Car.h>   // Freenove 4WD Car configuration
#include "Sensor_Table.h"

#include "PositionLog.h"

//****************************************
// Constants
//****************************************

#define GLF_DEBUG_MOTORS        0
#define GLF_DEBUG_STATES        0
#define GLF_ENABLE_POSITION_LOGGING 1
#define GLF_ENABLE_POSITION_LOG_PRINTING 1
#define GLF_LOG_START_INDEX      1
#define GLF_LOG_BLOCK_LENGTH     50

enum CHALLENGE_INDEX
{
    CHALLENGE_NONE = 0,
    CHALLENGE_BLF,      // 1
    CHALLENGE_GLF,      // 2
    CHALLENGE_ULF,      // 3
    // Add new values before this line
    CHALLENGE_MAX       // 4
};

//****************************************
// Parameter default values
//****************************************

#define DOWNLOAD_AREA       "/nvm/"

// Servo default starting position
#define SERVO_PAN_START     90  // Degrees
#define SERVO_TILT_START    15  // Degrees

// Telnet port number
#define TELNET_PORT         23

//****************************************
// Parameters
//****************************************

// Use the defalut values above in Parameters.h
#include "Parameters.h"

//****************************************
// Forward routine declarations
//****************************************

typedef void (*START_CHALLENGE)(Print * display);

bool contextCreate(void ** contextData, NetworkClient * client);
void blfStart(Print * display);
void glfStart(Print * display);
void glfStart(R4A_ROBOT_CHALLENGE * object);
void ulfStart(Print * display);
void ulfStart(R4A_ROBOT_CHALLENGE * object);

// Additional forward declarations
bool logPrintData();
void challengeInit();
void challengeStart();
void challengeStop();
bool robotCheckBatteryLevel();
void vk16k33NtpTime(uint32_t currentMsec);
void vk16k33DeltaTime(uint32_t milliseconds);
void robotNtpTimeSave();
void robotNtpTimeRestore();
void loopTimesMenu(const R4A_MENU_ENTRY * menuEntry, const char * command, Print * display);
void listClients(const R4A_MENU_ENTRY * menuEntry, const char * command, Print * display);
void serverInfo(const R4A_MENU_ENTRY * menuEntry, const char * command, Print * display);
void ulfStartMenu(const struct _R4A_MENU_ENTRY * menuEntry, const char * command, Print * display);
void logLineSensorData(uint32_t currentUsec, uint8_t state, uint8_t pow2Length);
void glfLogPositionData(uint32_t posCounter, uint8_t PT0);
bool logInit(const char ** stateTable, uint8_t stopState, const char * const * sensorTable, uint8_t sensorMask);
void blfStop(R4A_ROBOT_CHALLENGE * object);
void ulfStop(R4A_ROBOT_CHALLENGE * object);

//****************************************
// CPU core management
//****************************************

volatile bool core0Initialized;
volatile bool core1Initialized;

//****************************************
// I2C bus configuration
//****************************************

USE_I2C_DEVICE_TABLE;
USE_I2C_BUS_TABLE;

R4A_I2C_BUS * r4aI2cBus; // I2C bus for menu system

bool generalCallPresent;
bool ov2640Present;
bool pca9685Present;
bool pcf8574Present;
bool vk16k33Present;

//****************************************
// Battery macros
//****************************************

#define ADC_REFERENCE_VOLTAGE   3.48    // Volts

//****************************************
// Debugging
//****************************************

Print * debugPrint;

//****************************************
// Logging
//****************************************

typedef struct _POSITION_LOG_ENTRY {
    int _position;
    int _count;
} POSITION_LOG_ENTRY;

const size_t logBufferSize = 8192;

uint8_t * logBuffer;    // Buffer for logging
volatile uint8_t * logBufHead;  // Log entry insertion location
volatile uint8_t * logBufTail;  // Log entry removal location
uint32_t logStartUsec;  // Start time in microseconds

uint8_t lineSensors;    // Last value of the line sensors
uint8_t previousLineSensors;
int16_t robotLeftSpeed;
int16_t robotRightSpeed;

Print * logPrint;       // Network connection for logging
Print * getSerialPort = &Serial;  // Public serial/telnet port pointer

// Debug circular buffer for Core 0 printing
DebugMessage debugMessages[DEBUG_QUEUE_SIZE];
volatile int debugHead = 0;
volatile int debugTail = 0;

#define LOG_LINE_SENSOR_DATA_POW2LENGTH     4

//****************************************
// Loop globals
//****************************************

uint32_t loopCount;

#define LOOP_CORE_0_TIME_ENTRIES    8192
#define LOOP_CORE_1_TIME_ENTRIES    8192

R4A_TIME_USEC_t * loopCore0OutTimeUsec;
R4A_TIME_USEC_t * loopCore0TimeUsec;
R4A_TIME_USEC_t * loopCore1OutTimeUsec;
R4A_TIME_USEC_t * loopCore1TimeUsec;
uint32_t loopsCore0;
uint32_t loopsCore1;

//****************************************
// Menus
//****************************************

extern const R4A_MENU_TABLE menuTable[];
extern const int menuTableEntries;
extern const int menuTableIndexMax;
extern volatile bool DebugMsgFlag;  // Debug message flag from PositionLog
extern volatile char DebugMsg[100];  // Debug message buffer from PositionLog

//****************************************
// Motor support
//****************************************

USE_MOTOR_TABLE;

bool robotMotorSetSpeeds(int16_t left, int16_t right, Print * display = nullptr);

//****************************************
// Robot
//****************************************

#define ROBOT_MINIMUM_VOLTAGE       8.0 // Don't start robot if below this voltage

//****************************************
// Robot operation
//****************************************

bool ignoreBatteryCheck;
void robotIdle(uint32_t currentMsec);
void robotDisplayTime(uint32_t milliseconds);

R4A_ROBOT robot;

START_CHALLENGE challengeList[] =
{
    nullptr,
    blfStart,   // 1
    glfStart,   // 2
    ulfStart,   // 3
    // Add new values before this line
};
const int challengeListEntries = sizeof(challengeList) / sizeof(challengeList[0]);

//****************************************
// Serial menu support
//****************************************

R4A_MENU serialMenu;

//****************************************
// Servos
//****************************************

USE_SERVO_TABLE;

//****************************************
// SPI support - WS2812 LEDs
//****************************************

R4A_4WD_CAR_SPI_WS2812_GLOBALS;

//****************************************
// Web server
//****************************************

// Forward routine declarations
void webServerConfigUpdate(R4A_WEB_SERVER * object, httpd_config_t * config);
bool webServerRegisterErrorHandlers(R4A_WEB_SERVER * object);
bool webServerRegisterUriHandlers(R4A_WEB_SERVER * object);

// Web server object
R4A_WEB_SERVER webServer =
{
    webServerConfigUpdate,          // _configUpdate
    webServerRegisterErrorHandlers, // _registerErrorHandlers
    webServerRegisterUriHandlers,   // _registerUriHandlers
    80,         // _port
    nullptr,    // _webServer
};

//****************************************
// WiFi support
//****************************************

R4A_TELNET_SERVER telnet(4,
                         r4aTelnetContextProcessInput,
                         contextCreate,
                         r4aTelnetContextDelete);

const R4A_SSID_PASSWORD r4aWifiSsidPassword[] =
{
    {&wifiSSID1, &wifiPassword1},
    {&wifiSSID2, &wifiPassword2},
    {&wifiSSID3, &wifiPassword3},
    {&wifiSSID4, &wifiPassword4},
};
const int r4aWifiSsidPasswordEntries = sizeof(r4aWifiSsidPassword)
                                     / sizeof(r4aWifiSsidPassword[0]);

//*********************************************************************
// Entry point for the application
void setup()
{
    R4A_I2C_BUS * i2cBus;
    BaseType_t status;

    // Initialize the USB serial port
    Serial.begin(115200);
    Serial.println();
    Serial.printf("%s\r\n", __FILE__);

    // Display the core number
    log_d("setup() running on core %d\r\n", xPortGetCoreID());

    // Validate the tables
    log_v("validateTables");
    validateTables();

    // Get the parameters
    log_d("Calling r4aEsp32NvmGetParameters");
    r4aEsp32NvmGetParameters(&parameterFilePath);

    // Initialize the menus
    log_d("Calling r4aMenuBegin");
    r4aMenuBegin(&serialMenu, menuTable, menuTableEntries);

    // Set the ADC reference voltage
    log_d("Calling r4aEsp32VoltageSetReference");
    r4aEsp32VoltageSetReference(ADC_REFERENCE_VOLTAGE);

    // Turn off ESP32 Wrover blue LED when battery power is applied
    if (enableBatteryCheck)
    {
        log_d("Setting the blue LED\r\n");
        float batteryVoltage = READ_BATTERY_VOLTAGE(nullptr);
        int blueLED = (batteryVoltage > 2.)
                    ? ESP32_WROVER_BLUE_LED_ON : ESP32_WROVER_BLUE_LED_OFF;
        digitalWrite(BLUE_LED_BUZZER_PIN, blueLED);
    }

    // Delay to allow the hardware initialize
    delay(1000);

    // Start the core 0 task
    log_d("Calling xTaskCreatePinnedToCore");
    status = xTaskCreatePinnedToCore(
                  setupCore0,   // Function to implement the task
                  "Core 0",     // Name of the task
                  10000,        // Stack size in words
                  NULL,         // Task input parameter
                  0,            // Priority of the task
                  nullptr,      // Task handle.
                  0);           // Core where the task should run
    if (status != pdPASS)
        r4aReportFatalError("Failed to create the core 0 task!");
    log_d("Core 0 task started");

    // Initialize the I2C bus
    log_d("Calling r4aEsp32I2cBusBegin");
    r4aEsp32I2cBusBegin(&esp32I2cBus,
                        I2C_SDA,
                        I2C_SCL,
                        R4A_I2C_FAST_MODE_HZ,
                        false);
    i2cBus = &esp32I2cBus._i2cBus;
    r4aI2cBus = i2cBus;

    // Allow I2C devices time to power up
    delay(100);

    // Enumerate the I2C bus
    log_d("Calling r4aI2cBusEnumerate");
    r4aI2cBusEnumerate(r4aI2cBus);

    // Determine which devices are present
    log_d("Calling r4aI2cBusIsDevicePresent");
    generalCallPresent = r4aI2cBusIsDevicePresent(i2cBus, R4A_I2C_GENERAL_CALL_DEVICE_ADDRESS);
    ov2640Present = r4aI2cBusIsDevicePresent(i2cBus, OV2640_I2C_ADDRESS);
    pca9685Present = r4aI2cBusIsDevicePresent(i2cBus, PCA9685_I2C_ADDRESS);
    pcf8574Present = r4aI2cBusIsDevicePresent(i2cBus, PCF8574_I2C_ADDRESS);
    vk16k33Present = r4aI2cBusIsDevicePresent(i2cBus, VK16K33_I2C_ADDRESS);

    // Reset the I2C devices
    if (generalCallPresent)
    {
        log_d("Calling r4aI2cCallSwReset");
        r4aI2cCallSwReset(r4aI2cBus);
    }

    // Initialize the PCA9685
    log_d("Calling pca9685.begin");
    if (pca9685.begin())
    {
        // Initialize the Pan/Tilt servos
        log_v("Calling servoPan.positionSet");
        servoPan.positionSet(servoPanStartDegrees);
        log_v("Calling servoTilt.positionSet");
        servoTilt.positionSet(servoTiltStartDegrees);
    }

    // Initialize the PCF8574
    log_d("Calling pcf8574.write");
    pcf8574.write(0xff);

    // Initialize the VK16K33
    if (vk16k33Present)
    {
        log_d("Calling r4aVk16k33Setup");
        if (!r4aVk16k33Setup(&vk16k33))
            r4aReportFatalError("Failed to initialize the VK16K33 LED Matrix controller!");
    }

    // Initialize the robot
    r4aRobotInit(&robot,
                 xPortGetCoreID(),       // CPU core
                 robotIdle,              // Idle routine
                 robotDisplayTime);      // Time display routine

    // Allocate the loop buffers
    uint32_t length = sizeof(R4A_TIME_USEC_t) * LOOP_CORE_1_TIME_ENTRIES;
    loopCore1TimeUsec = (R4A_TIME_USEC_t *)r4aMalloc(length, "Core 1 loop time buffer (loopCore1TimeUsec)");
    if (!loopCore1TimeUsec)
        r4aReportFatalError("Failed to allocate loopCore1TimeUsec!");
    loopCore1OutTimeUsec = (R4A_TIME_USEC_t *)r4aMalloc(length, "Core 1 out of loop time buffer (loopCore1OutTimeUsec)");
    if (!loopCore1OutTimeUsec)
        r4aReportFatalError("Failed to allocate loopCore1OutTimeUsec!");

    //****************************************
    // Synchronize with core 0
    //****************************************

    // Wait for the other core to finish initialization
    log_d("Waiting for setupCore0 to complete");
    while (!core0Initialized)
        delayMicroseconds(1);

    //****************************************
    // Core 1 completed initialization
    //****************************************

    // Finished with the initialization
    log_d("setup complete");
    core1Initialized = true;

    Serial.println("Setup complete xxx");  // XXXXXX

    //****************************************
    // Start the requested challenge
    //****************************************

    if (startIndex && (startIndex < CHALLENGE_MAX))
    {
        bool ignore;

        ignore = ignoreBatteryCheck;
        ignoreBatteryCheck = true;
        challengeList[startIndex](&Serial);
        ignoreBatteryCheck = ignore;
    }

    //****************************************
    // Execute loop forever
    //****************************************
}

//*********************************************************************
// Idle loop for core 1 of the application
void loop()
{
    uint32_t currentMsec;
    R4A_TIME_USEC_t currentUsec;
    R4A_TIME_USEC_t endUsec;
    static R4A_TIME_USEC_t loopEndTimeUsec;
    static uint32_t loopIndex;
    bool saveLoopTime;

    // Remember the start of the loop
    currentUsec = esp_timer_get_time();

    // Determine if the loop times should be saved;
    saveLoopTime = r4aRobotIsRunning(&robot);

    // Get the time since boot
    currentMsec = millis();

    // Perform the robot challenge
    log_d("r4aRobotUpdate");
    r4aRobotUpdate(&robot, currentMsec);

    // Account for this loop
    loopCount += 1;

    // Determine if the loop times should be saved
    endUsec = esp_timer_get_time();
    if (saveLoopTime)
    {
        // Count the loops
        if (loopsCore1 < LOOP_CORE_1_TIME_ENTRIES)
            loopsCore1 += 1;

        // Computing the time outside the loop
        loopCore1OutTimeUsec[loopIndex] = currentUsec - loopEndTimeUsec;

        // Compute the time inside the loop
        loopCore1TimeUsec[loopIndex] = endUsec - currentUsec;

        // Set the next loop index
        loopIndex = (loopIndex + 1) % LOOP_CORE_1_TIME_ENTRIES;
    }
    loopEndTimeUsec = endUsec;
}

//*********************************************************************
// Push message to debug queue (called from any core)
void debugQueuePush(const char* msg) {
    int next = (debugHead + 1) % DEBUG_QUEUE_SIZE;
    if (next != debugTail) {  // Check if queue is not full
        strncpy(debugMessages[debugHead].msg, msg, MAX_DEBUG_MSG_LEN - 1);
        debugMessages[debugHead].msg[MAX_DEBUG_MSG_LEN - 1] = '\0';
        debugHead = next;
    }
}

//*********************************************************************
// Print debug messages from queue (called from Core 0)
void debugQueuePrint() {
    while (debugTail != debugHead) {
        Serial.println(debugMessages[debugTail].msg);
        debugTail = (debugTail + 1) % DEBUG_QUEUE_SIZE;
    }
}

//*********************************************************************
// Setup for core 0
void setupCore0(void *parameter)
{
    // Display the core number
    log_d("setupCore0() running on core %d", xPortGetCoreID());

    // Initialize the SPI controller and WS2812 RGB LEDs
    R4A_4WD_CAR_SPI_WS2812_SETUP(1);

    // Start WiFi if enabled
    log_d("Calling wifiBegin");
    r4aWifiBegin();

    // Initialize the NTP client
    if (ntpEnable)
    {
        log_d("Calling r4aNtpSetup");
        r4aNtpSetup(-10 * R4A_SECONDS_IN_AN_HOUR, true);
    }

    // Initialize the web server
    r4aWebServerInit(0);

    // Enable web server debugging
    r4aWebServerDebug = webServerDebug ? &Serial : nullptr;

    // Allocate the loop buffers
    uint32_t length = sizeof(R4A_TIME_USEC_t) * LOOP_CORE_0_TIME_ENTRIES;
    loopCore0TimeUsec = (R4A_TIME_USEC_t *)r4aMalloc(length, "Core 0 loop time buffer (loopCore0TimeUsec)");
    if (!loopCore0TimeUsec)
        r4aReportFatalError("Failed to allocate loopCore0TimeUsec!");
    loopCore0OutTimeUsec = (R4A_TIME_USEC_t *)r4aMalloc(length, "Core 0 out of loop time buffer (loopCore0OutTimeUsec)");
    if (!loopCore0OutTimeUsec)
        r4aReportFatalError("Failed to allocate loopCore0OutTimeUsec!");

    //****************************************
    // Core 0 completed initialization
    //****************************************

    log_d("setupCore0 complete");

    // Finished with the initialization
    core0Initialized = true;

    //****************************************
    // Synchronize with core 1
    //****************************************

    log_d("Waiting for setup to complete");

    // Wait for the other core to finish initialization
    while (!core1Initialized)
        delayMicroseconds(1);

    //****************************************
    // Execute loopCore0 forever
    //****************************************

    log_d("Calling loopCore0");
    while (1)
        loopCore0();
}

//*********************************************************************
// Idle loop for core 0 the application
//**************************
// add call to position log printing here



void loopCore0()
{
    uint32_t currentMsec;
    R4A_TIME_USEC_t currentUsec;
    R4A_TIME_USEC_t endUsec;
    static uint32_t lastBatteryCheckMsec;
    static R4A_TIME_USEC_t loopEndTimeUsec;
    static uint32_t loopIndex;
    bool saveLoopTime;

    // Remember the start of the loop
    currentUsec = esp_timer_get_time();

    // Determine if the loop times should be saved;
    saveLoopTime = r4aRobotIsRunning(&robot);

    // Turn on the ESP32 WROVER blue LED when the battery power is OFF
    currentMsec = millis();
    if (enableBatteryCheck)
    {
        if ((currentMsec - lastBatteryCheckMsec) >= 100)
        {
            lastBatteryCheckMsec = currentMsec;
            log_d("READ_BATTERY_VOLTAGE");
            float batteryVoltage = READ_BATTERY_VOLTAGE(nullptr);
            int blueLED = (batteryVoltage > 2.)
                        ? ESP32_WROVER_BLUE_LED_ON : ESP32_WROVER_BLUE_LED_OFF;
            digitalWrite(BLUE_LED_BUZZER_PIN, blueLED);
        }
    }

    // Update the LEDs
    log_d("car.ledsUpdate");
    car.ledsUpdate(currentMsec);

    // Update the WiFi status
    r4aWifiUpdate();

    // Determine if WiFi station mode is configured
    if (r4aWifiSsidPasswordEntries)
    {
        // Check for NTP updates
        if (ntpEnable && (r4aNtpIsTimeValid() == false))
        {
            log_d("r4aNtpUpdate");
            r4aNtpUpdate(r4aWifiStationOnline);
        }

        log_d("telnet.update");
        telnet.update(telnetEnable, r4aWifiStationOnline);

        // Update the web server
        log_d("r4aWebServerUpdate");
        r4aWebServerUpdate(&webServer, r4aWifiStationOnline && webServerEnable);
    }

    // Display the robot's runtime
    if (robotRunTime && r4aRobotIsRunning(&robot))
    {
        static uint32_t lastMsec;
        if ((currentMsec - lastMsec) >= 100)
        {
            lastMsec = currentMsec;
            robotDisplayTime(r4aRobotGetRunTime(&robot, currentMsec));
        }
    }

    // Update the time display
    else if (robotNtpTime && r4aNtpIsTimeValid() && (!r4aRobotIsActive(&robot)))
        vk16k33NtpTime(currentMsec);

    // Process serial commands
    log_d("r4aSerialMenu");
    r4aSerialMenu(&serialMenu);

    // Determine if the loop times should be saved
    endUsec = esp_timer_get_time();
    if (saveLoopTime)
    {
        // Count the loops
        if (loopsCore0 < LOOP_CORE_0_TIME_ENTRIES)
            loopsCore0 += 1;

        // Computing the time outside the loop
        loopCore0OutTimeUsec[loopIndex] = currentUsec - loopEndTimeUsec;

        // Compute the time inside the loop
        loopCore0TimeUsec[loopIndex] = endUsec - currentUsec;

        // Set the next loop index
        loopIndex = (loopIndex + 1) % LOOP_CORE_0_TIME_ENTRIES;
    }

    // Print debug messages from queue
    debugQueuePrint();

    // Print debug message (do not perform dumps here; dumps are controlled by Trigger)
    if (DebugMsgFlag) {
        Serial.println((char*)DebugMsg);
        DebugMsgFlag = false; // clear after printing to avoid repeated prints

    // Handle position-log trigger/dump on Core 0 (printing and dump must run here)
    handlePositionLogCore0();
    }


    // Update the loop time
    loopEndTimeUsec = endUsec;
}

//*********************************************************************
// Validate the tables
void validateTables()
{
    // Validate the challenge entries
    if (CHALLENGE_MAX != challengeListEntries)
        r4aReportFatalError("CHALLENGE_MAX must equal challengeListEntries!");

    // Validate the menu table index values
    if (menuTableEntries != (menuTableIndexMax - 1))
    {
        getSerialPort->printf("menuTableEntries: %d\r\n", menuTableEntries);
        getSerialPort->printf("menuTableIndexMax - 1: %d\r\n", menuTableIndexMax - 1);
        r4aReportFatalError("Fix menuTableEntries to match MENU_TABLE_INDEX");
    }
}
