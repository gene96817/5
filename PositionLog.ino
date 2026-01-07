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

// LOG_ENTRY structure from Log.ino
typedef struct _LOG_ENTRY
{
    uint8_t _logType;
    uint8_t _pow2Length;
    uint8_t _state;
    uint8_t _data8;
    uint32_t _microSec;
    uint32_t _loopCount;
    int16_t _leftSpeed;
    int16_t _rightSpeed;
} LOG_ENTRY;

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

// Note: Old circular buffer logging code removed
// Position logging now uses the unified Log.ino system via glfLogPositionData()

//*********************************************************************
// Log the position data (PT0 and position_counter)
void glfLogPositionData(uint32_t currentUsec, uint8_t PT0, uint32_t posCounter)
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
        Serial.printf("ERROR: Position log buffer full, %d uSec!\r\n", currentUsec);
        return;
    }

    // Add an entry to the log buffer
    logEntry->_logType = LOG_TYPE_POSITION;
    logEntry->_pow2Length = 4;  // sizeof(LOG_ENTRY) = 16 = 2^4
    logEntry->_state = 0;       // Not used for position logging
    logEntry->_data8 = PT0;
    logEntry->_microSec = currentUsec;
    logEntry->_loopCount = posCounter;
    logEntry->_leftSpeed = 0;   // Not used for position logging
    logEntry->_rightSpeed = 0;  // Not used for position logging

    // Insert this entry into the log buffer
    logBufHead = (uint8_t *)logNext;
}

//*********************************************************************
// Display the position log entries
bool glfLogPositionPrint(LOG_ENTRY * logEntry, LOG_ENTRY * logNext)
{
    uint32_t microseconds;
    uint32_t seconds;
    static bool headerPrinted = false;

    // Display the header if necessary
    if (!headerPrinted)
    {
        logPrint->printf("\r\n");
        logPrint->printf("--------------------------------------------------------------------------------\r\n");
        logPrint->printf("Position Log\r\n");
        logPrint->printf("--------------------------------------------------------------------------------\r\n");
        logPrint->printf(" Elapsed Time     Position Counter  PT0\r\n");
        logPrint->printf("-------------     ----------------  ---\r\n");
        headerPrinted = true;
    }

    // Compute the challenge time
    microseconds = logEntry->_microSec - logStartUsec;
    seconds = microseconds / (1000 * 1000);
    microseconds -= seconds * 1000 * 1000;

    // Format and display the log entry
    logPrint->printf("%6ld.%06ld     %16ld  %3d\r\n",
                     seconds,
                     microseconds,
                     logEntry->_loopCount,
                     logEntry->_data8);

    // Remove this entry from the log buffer
    logBufTail = (uint8_t *)logNext;

    // Successfully output the data
    return true;
}

void PositionLog::push(uint8_t position) {
    // Store the new entry
    buffer[writeIndex].sequenceNumber = currentSequence++;
    buffer[writeIndex].position = position;

    // Move write pointer
    writeIndex = (writeIndex + 1) % BUFFER_SIZE;

    // If buffer is full, move read pointer to maintain FIFO behavior
    if (writeIndex == readIndex) {
        readIndex = (readIndex + 1) % BUFFER_SIZE;
        isFull = true;
    }

    // Increment position counter; this is the position for the next reading
    position_counter++;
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

void PositionLog::printDebugEntries(Print * output, size_t n) {
    if (isEmpty() || n == 0) {
        output->println("Buffer is empty or zero entries requested");
        return;
        }

    PositionLogEntry* entries = new PositionLogEntry[n];
    size_t count = getRecentEntries(entries, n);

    // Print most recent sequence number
    output->printf("Position Log  %lu  ", entries[0].sequenceNumber);

    // Print position values (newest to oldest)
    for (size_t i = 0; i < count; i++) {
        output->printf("%d ", entries[i].position);
    }
    output->println();

    delete[] entries;
}