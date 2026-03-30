
#ifndef FOUR_GENES_LINE_FOLLOWING_H
#define FOUR_GENES_LINE_FOLLOWING_H

// derate factor to the speeds in the state table

extern bool g_trace;  // Enable/disable trace printing
extern volatile int PT1, PT2;  // Sensor position values
extern volatile bool Trigger;  // Position log trigger
extern volatile int TriggerDelay;  // Trigger delay counter
extern volatile int TriggerCounter;  // Trigger counter

// Debug printing on Core 0
#define MAX_DEBUG_MSG_LEN 200
#define DEBUG_QUEUE_SIZE 10

struct DebugMessage {
    char msg[MAX_DEBUG_MSG_LEN];
};

extern DebugMessage debugMessages[DEBUG_QUEUE_SIZE];
extern volatile int debugHead;
extern volatile int debugTail;

void debugQueuePush(const char* msg);

// Macro for printf-style debug printing routed through Core 0
// Supports both with and without format arguments
#define DEBUG_PRINTF(fmt, ...) do { \
    char _msg[MAX_DEBUG_MSG_LEN]; \
    snprintf(_msg, MAX_DEBUG_MSG_LEN, fmt, ##__VA_ARGS__); \
    debugQueuePush(_msg); \
} while(0)

// Function declarations
void pushHistory(int value);
void glfLogSensorData(uint32_t readCount, uint8_t sensorValue);
void sensorLogPrintBlock(size_t blockLength);
void glfPositionLogInit();
// Print up to TriggerDelay entries (used by Core 0). Returns number printed.
int dumpPositionLogBuffer();
// Set the trigger for delayed dump. If 'force' is true an existing active
// trigger will be overwritten. Returns true on success, false if a trigger
// was already active and 'force' was false.
// Note: the default value for the 'force' parameter is declared in PositionLog.h
// (bool setPositionLogTrigger(int delay, bool force = false));
bool setPositionLogTrigger(int delay, bool force);
void cancelPositionLogTrigger();
int processState(int PT1, int PT2);
void executeAction();

// State action structure
typedef struct _StateAction {
    int speed;
    int direction;
    const char* comment;
} StateAction;

#endif // FOUR_GENES_LINE_FOLLOWING_H