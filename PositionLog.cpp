//
// Created by Eugene Chang on 10/15/25.
//
#include "PositionLog.h"
#include <algorithm>  // for std::min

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

/*********** Prints a diagnostic log that looks like this.

Most recent entries (newest to oldest):
Index   Seq#    Value
------------------------
  0     42      5
  1     41      3
  2     40      4
------------------------
Buffer status: writeIndex=7, readIndex=0, isFull=false
*************/

void PositionLog::printDebugEntries(Print& output, size_t n) {
    if (isEmpty() || n == 0) {
        Serial.println("Buffer is empty or zero entries requested");
        return;
        }

    PositionLogEntry* entries = new PositionLogEntry[n];
    size_t count = getRecentEntries(entries, n);

    // Print most recent sequence number
    Serial.printf("Position Log  %lu  ", entries[0].sequenceNumber);

    // Print position values (newest to oldest)
    for (size_t i = 0; i < count; i++) {
        Serial.printf("%d ", entries[i].position);
    }
    Serial.println();

    delete[] entries;
}

void processPositionLogging(uint32_t positions_to_print, bool force) {
    static int last_printed_counter = -1;
    if (force || (position_counter % positions_to_print == 0 && position_counter != last_printed_counter)) {
        Serial.printf("\nTime %lu ms:\n", glfRunTime);
        positionLog.printDebugEntries(Serial, positions_to_print);
        last_printed_counter = position_counter;
    }
}