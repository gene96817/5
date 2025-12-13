//
// Created by Eugene Chang on 10/15/25.
//

#ifndef POSITIONLOG_H
#define POSITIONLOG_H

#include <Arduino.h>

extern int position_counter;
extern uint32_t glfRunTime;

// Function declaration
void processPositionLogging(uint32_t positions_to_print, bool force = false);

// Define the entry structure
struct PositionLogEntry {
    uint32_t sequenceNumber;
    uint8_t position;
};

class PositionLog {
private:
    static constexpr size_t BUFFER_SIZE = 100;
    PositionLogEntry buffer[BUFFER_SIZE];
    size_t writeIndex = 0;
    size_t readIndex = 0;
    uint32_t currentSequence = 0;
    bool isFull = false;

    size_t getIndexNBack(size_t n) const;

public:
    PositionLog() = default;

    bool isEmpty() const;
    size_t size() const;
    void push(uint8_t position);
    size_t getRecentEntries(PositionLogEntry* entries, size_t n);
    void printRecentEntriesTable(Print& output, size_t n, size_t entriesPerRow);
    void printRecentPositions(Print& output, size_t n);
    void dumpLog(Print& output, size_t n, size_t entriesPerRow);
    void reset(){
        writeIndex = 0;
        readIndex = 0;
        currentSequence = 0;
        isFull = false;
        position_counter = 0;
        }
    void printDebugEntries(Print& output, size_t n);
   };
    extern PositionLog positionLog;  // Declaration of the global instance


#endif // POSITION_LOG_H


