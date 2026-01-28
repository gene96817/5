//
// Created by Eugene Chang on 10/15/25.
//
#include "PositionLog.h"
#include <algorithm>  // for std::min

//****************************************
// Position log type for LOG_TYPE enum
//****************************************
#define LOG_TYPE_POSITION 1

//****************************************
// External declarations from Log.ino
//****************************************
extern Print * logPrint;
extern uint8_t * logBuffer;
extern volatile uint8_t * logBufHead;
extern volatile uint8_t * logBufTail;
extern const size_t logBufferSize;
extern uint32_t logStartUsec;

// Forward declaration of LOG_ENTRY structure from Log.ino
struct _LOG_ENTRY;
typedef struct _LOG_ENTRY LOG_ENTRY;

// Global instance definition
PositionLog positionLog;
int position_counter = 0;

bool PositionLog::isEmpty() const {
    return !isFull && (writeIndex == readIndex);
}

size_t PositionLog::size() const {
    if (isFull) return BUFFER_SIZE;
    return (writeIndex >= readIndex) ? writeIndex - readIndex : BUFFER_SIZE - (readIndex - writeIndex);
}

// Initialize the log buffer
bool glfPositionLogInit( )
{
    LOG_ENTRY * logEntry;

    // Attempt to allocate the log buffer
    if (logBuffer == nullptr)
        logBuffer = (uint8_t *)r4aMalloc(logBufferSize, "Log Buffer");

    logBufTail = logBuffer;
	logBufHead = logBuffer;
	if (logBuffer)
    {
        logEntry = (LOG_ENTRY *)logBuffer;
        memset(logEntry, 0, sizeof(*logEntry));
    }
    return (logBuffer != nullptr);
}

//*********************************************************************
// Log the position data (PT0 and position_counter)
void glfLogPositionData(uint8_t PT0, uint32_t posCounter)
{
    LOG_ENTRY * logEntry;
    LOG_ENTRY * logNext;

    // Verify that logging is running
    if ((logPrint == nullptr)       // Not logging
        || (logBuffer == nullptr)   // No buffer
        || (logBufHead == nullptr)) // No head
        return;

    // Determine the next buffer location
    logEntry = (LOG_ENTRY *)logBufHead;
    logNext = (LOG_ENTRY *)((uint8_t *)logEntry + sizeof(LOG_ENTRY));
    if (logNext >= (LOG_ENTRY *)&logBuffer[logBufferSize])
        logNext = (LOG_ENTRY *)logBuffer;

    // Verify that there is space in the buffer
    if (logNext == (LOG_ENTRY *)logBufTail)  // Buffer full
    {
        Serial.printf("ERROR: Position log buffer full!\r\n");
        return;
    }

    // Add an entry to the log buffer
    logEntry->_logType = LOG_TYPE_POSITION;
    logEntry->_pow2Length = 4;  // sizeof(LOG_ENTRY) = 16 = 2^4
    logEntry->_state = 0;       // Not used for position logging
    logEntry->_data8 = PT0;
    logEntry->_microSec = 0;    // Not used for position logging
    logEntry->_loopCount = posCounter;
    logEntry->_leftSpeed = 0;   // Not used for position logging
    logEntry->_rightSpeed = 0;  // Not used for position logging

    // Insert this entry into the log buffer
    logBufHead = (uint8_t *)logNext;
}

//*********************************************************************
// Display the position log entries (newest to oldest)
bool glfLogPositionPrint(LOG_ENTRY * logEntry, LOG_ENTRY * logNext)
{
    static uint8_t tempBuffer[40];
    static uint32_t tempLoopCount[40];
    static int entryCount = 0;

    // Collect entries into temporary buffer
    tempBuffer[entryCount] = logEntry->_data8;
    tempLoopCount[entryCount] = logEntry->_loopCount;

    entryCount++;

    // Remove this entry from the log buffer
    logBufTail = (uint8_t *)logNext;

    // After 40 entries, print in reverse order (newest to oldest)
    if (entryCount >= 40)
    {
        // Print header with the newest sequence number
        logPrint->printf("Position Trace: %lu ", tempLoopCount[entryCount - 1] + 39);

        // Print positions from newest to oldest (reverse order)
        for (int i = entryCount - 1; i >= 0; i--)
        {
            logPrint->printf(" %d", tempBuffer[i]);
        }

        logPrint->printf("\r\n");
        entryCount = 0;
        // return false here to allow exit after a line of trace log XXXX
        return false;
    }

    // Successfully output the data
    return true;
}

bool glfPositionlogPrintEntry()
{
    LOG_ENTRY * logEntry;
    LOG_ENTRY * logNext;

    // Verify that logging is enabled
    if ((logPrint == nullptr)           // No output device
        || (logBuffer == nullptr)       // No buffer
        || (logBufHead == nullptr)      // No head
        || (logBufTail == nullptr))     // No tail
    {
        return false;
    }

    // Determine if the buffer is empty
    if (logBufHead == logBufTail)   // Empty list
        return false;

    // Compute the location of the next log entry
    logEntry = (LOG_ENTRY *)logBufTail;
    if (logEntry->_pow2Length)
        logNext = (LOG_ENTRY *)((uint8_t *)logEntry + (1 << logEntry->_pow2Length));
    else
        logNext = logEntry;
    if (logNext >= (LOG_ENTRY *)&logBuffer[logBufferSize])
        logNext = (LOG_ENTRY *)logBuffer;

    // Print the log entry
    return glfLogPositionPrint(logEntry, logNext);
}

// get index for entry N positions from the head (most recent)
size_t PositionLog::getIndexNBack(size_t n) const {
    if (n >= BUFFER_SIZE) {
        n = BUFFER_SIZE - 1;  // Clamp to maximum available
    }
    // Handle wraparound using modulo arithmetic
    return (writeIndex + BUFFER_SIZE - n - 1) % BUFFER_SIZE;
}

//returns an array entries of length n
// the elements are the most recent n positions
size_t PositionLog::getRecentEntries(PositionLogEntry* entries, size_t n) {
    if (isEmpty() || n == 0) return 0;

    size_t available = size();
    size_t count = std::min(n, available);

    for (size_t i = 0; i < count; i++) {
        size_t idx = getIndexNBack(i);
        entries[i] = buffer[idx];
    }
    return count;
}

void PositionLog::printDebugEntries(Print & output, size_t n) {
    if (isEmpty() || n == 0) {
        output.println("Buffer is empty or zero entries requested");
        return;
        }

    PositionLogEntry* entries = new PositionLogEntry[n];
    size_t count = getRecentEntries(entries, n);

    // Print most recent sequence number
    output.printf("Position Log  %lu  ", entries[0].sequenceNumber);

    // Print position values (newest to oldest)
    for (size_t i = 0; i < count; i++) {
        output.printf("%d ", entries[i].position);
    }
    output.println();

    delete[] entries;
}