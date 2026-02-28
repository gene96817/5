
#ifndef FOUR_GENES_LINE_FOLLOWING_H
#define FOUR_GENES_LINE_FOLLOWING_H

// derate factor to the speeds in the state table

extern bool g_trace;  // Enable/disable trace printing
extern int PT1, PT2;  // Sensor position values

// Function declarations
void pushHistory(int value);
void glfLogSensorData(uint32_t readCount, uint8_t sensorValue);
void sensorLogPrintBlock(size_t blockLength);
bool glfPositionLogInit();
bool glfPositionlogPrintEntry();
int processState(int PT1, int PT2);
void executeAction();

// State action structure
typedef struct _StateAction {
    int speed;
    int direction;
    const char* comment;
} StateAction;

#endif // FOUR_GENES_LINE_FOLLOWING_H