//
// Created by Eugene Chang on 04/06/26.
// Ring buffer implementation for Position logging
//

#include "PositionLog.h"
// Use GCC atomic builtins for a lightweight spinlock (no FreeRTOS dependency)

//****************************************
// Ring Buffer Configuration
//****************************************
#define LogSize 1000

//****************************************
// Ring Buffer Structure
//****************************************
struct PositionLogBuffer {
    uint32_t runtime;
    uint32_t entryCount;
    uint8_t position;
};

//****************************************
// Ring Buffer Variables
//****************************************
PositionLogBuffer PositionLog[LogSize];
volatile int headPointer = 0;  // Points to position for storing next entry
volatile int tailPointer = 0;  // Points to position of oldest valid entry
volatile bool bufferFull = false;
volatile int positionCounter = 0;  // Global position counter

// portMUX spinlock to protect headPointer/tailPointer and buffer state across cores/tasks
portMUX_TYPE positionLogMux = portMUX_INITIALIZER_UNLOCKED;

//****************************************
// Trigger Variables
// Set Trigger before a problem spot
// Set TriggerDelay to wait for robot to pass the problem spot for N readings and then dump the buffer
//****************************************
volatile bool Trigger = false;      // Trigger is set in 1seeTrack.ino
volatile bool HaltingTrigger = false; // Set when halting condition is reached
int TriggerSensitivity = 5;        // number of sequential 7s to trigger
volatile int TriggerDelay = 0;  // Total entries to print (history + post-trigger)
volatile int TriggerRequestedCount = 0;  // Original number of post-trigger entries requested
volatile int TriggerCounter = 0;  // Count entries since trigger was set
volatile int TriggerPrintedTotal = 0;  // Cumulative count of entries printed across multiple dump calls
volatile bool DebugMsgFlag = false;
volatile char DebugMsg[100] = "";

//****************************************
// Initialize ring buffer
//****************************************
void glfPositionLogInit() {
    headPointer = 0;
    tailPointer = 0;
    bufferFull = false;
    PositionLog[0].runtime = 0;
    PositionLog[0].entryCount = 0;
    PositionLog[0].position = 0;
    Trigger = false;
    HaltingTrigger = false;
    TriggerDelay = 0;
    TriggerRequestedCount = 0;
    TriggerCounter = 0;
    TriggerPrintedTotal = 0;

    // Ensure portMUX is in unlocked state (initializer already does this)
    // no runtime init required
}

//****************************************
// Set trigger for delayed dump
//****************************************
bool setPositionLogTrigger(int delay) {
    bool triggerAlreadySet = false;
    int currentRequestedCount = 0;
    int currentRemaining = 0;
    int available = 0;

    bool triggerSetOrExtended = false;

    // Snapshot state under the lock
    portENTER_CRITICAL(&positionLogMux);
    triggerAlreadySet = Trigger || HaltingTrigger;
    currentRequestedCount = TriggerRequestedCount;
    currentRemaining = (TriggerRequestedCount > TriggerCounter) ? (TriggerRequestedCount - TriggerCounter) : 0;
    
    if (bufferFull) {
        available = LogSize;
    } else {
        if (headPointer >= tailPointer)
            available = headPointer - tailPointer;
        else
            available = LogSize - tailPointer + headPointer;
    }
    portEXIT_CRITICAL(&positionLogMux);

    // Clamp delay to valid range
    if (delay < 0) delay = 0;
    if (delay > 10000) delay = 10000;

    DEBUG_PRINTF("300 setPositionLogTrigger %lu trigger=%d requested=%d remaining=%d new_delay=%d available=%d\r\n",
                 glfRunTime, triggerAlreadySet, currentRequestedCount, currentRemaining, delay, available);

    portENTER_CRITICAL(&positionLogMux);
    
    if (triggerAlreadySet) {
        // Extend the existing dump if the new delay covers more future entries than remaining
        if (delay > currentRemaining) {
            TriggerRequestedCount = TriggerCounter + delay;
            TriggerDelay = delay; // TriggerDelay is used as "total to print" in some places, but let's keep it consistent
            DEBUG_PRINTF("302 Trigger extended: new RequestedCount=%d\r\n", TriggerRequestedCount);
            triggerSetOrExtended = true;
        }
        Trigger = true; // Ensure Trigger is true even if it was HaltingTrigger extending
    } else {
        // Initial trigger
        Trigger = true;
        TriggerDelay = delay;
        TriggerRequestedCount = delay;
        TriggerCounter = 0;
        TriggerPrintedTotal = 0;
        triggerSetOrExtended = true;

        // Requirement: begin printing from the last 200 logged positions
        if (available > 200) {
            tailPointer = (headPointer - 200 + LogSize) % LogSize;
        }
        // If available <= 200, tailPointer stays where it is
        
        DEBUG_PRINTF("301 trigger set %lu (history capped to 200)\r\n", glfRunTime);
    }
    
    portEXIT_CRITICAL(&positionLogMux);

    return triggerSetOrExtended;
}

//****************************************
// Cancel/reset trigger
//****************************************
void cancelPositionLogTrigger() {
    portENTER_CRITICAL(&positionLogMux);
    Trigger = false;                     // Turn trigger off
    HaltingTrigger = false;
    TriggerDelay = 0;
    TriggerRequestedCount = 0;
    TriggerCounter = 0;                  // counter is reset, nothing to print
    tailPointer = headPointer;           // buffer is empty
    portEXIT_CRITICAL(&positionLogMux);

    // DEBUG_PRINTF("303 PositionLog: trigger cancelled\r\n");

}

//****************************************
// Trigger handling
// TriggerCounter advances exactly when a new position is logged (in glfLogPositionData).
//****************************************

//****************************************
// Dump buffer (print all entries, oldest to newest)
// This should run in Core 0;
//****************************************
// Print up to TriggerDelay entries starting at tailPointer. Returns the
// number of entries actually printed.
int dumpPositionLogBuffer() {
    // Print all available entries from the ring buffer.
    // Returns the number of entries actually printed.

    // Snapshot available entries under the lock to avoid races with logging
    int available = 0;
    int startIndex = 0;
    portENTER_CRITICAL(&positionLogMux);
    if (bufferFull) {
        available = LogSize;
    } else {
        if (headPointer >= tailPointer)
            available = headPointer - tailPointer;
        else
            available = LogSize - tailPointer + headPointer;
    }
    startIndex = tailPointer;     // print oldest entries first
    portEXIT_CRITICAL(&positionLogMux);

    // If nothing to print, exit
    if (available <= 0) {
        return 0;
    }

    int toPrint = available;

    // Build complete report
    char line[MAX_DEBUG_MSG_LEN];
    int offset = 0;

    for (int i = 0; i < toPrint; i++) {
        int index = (startIndex + i) % LogSize;
        int currentPos = PositionLog[index].position;

        // Start a new line every 40 entries
        if (i % 40 == 0) {
            if (offset > 0) {
                DEBUG_PRINTF("%s\r\n", line);
            }
            offset = snprintf(line, MAX_DEBUG_MSG_LEN, "305 Time: %lu Seq: %lu ",
                             PositionLog[index].runtime,
                             PositionLog[index].entryCount);
        }

        // Append the position
        if (offset < MAX_DEBUG_MSG_LEN - 5) {
            offset += snprintf(line + offset, MAX_DEBUG_MSG_LEN - offset, " %d", currentPos);
        }
    }

    if (offset > 0) {
        DEBUG_PRINTF("%s\r\n", line);
    }

    // Update tailPointer and clear bufferFull if we removed entries
    portENTER_CRITICAL(&positionLogMux);
    tailPointer = (tailPointer + toPrint) % LogSize;
    bufferFull = false;
    portEXIT_CRITICAL(&positionLogMux);

    return toPrint;
}

//****************************************
// Dump entire current buffer contents (oldest to newest)
// This prints all entries currently stored in the ring buffer and
// advances tailPointer to headPointer (emptying the buffer).
// Uses portMUX to protect pointer reads/updates.
//****************************************
void dumpPositionLogContents() {
    int startIndex;
    int toPrint = 0;

    // Protect reading head/tail/bufferFull
    portENTER_CRITICAL(&positionLogMux);
    if (bufferFull) {
        toPrint = LogSize;
    } else {
        if (headPointer >= tailPointer)
            toPrint = headPointer - tailPointer;
        else
            toPrint = LogSize - tailPointer + headPointer;
    }
    startIndex = tailPointer;
    portEXIT_CRITICAL(&positionLogMux);

    // Nothing to print
    if (toPrint <= 0) {
        DEBUG_PRINTF("306 PositionLog: no entries to dump %lu ms\r\n", glfRunTime);
        return;
    }

    char line[MAX_DEBUG_MSG_LEN];
    int offset = 0;

    for (int i = 0; i < toPrint; i++) {
        int index = (startIndex + i) % LogSize;
        int currentPos = PositionLog[index].position;

        // Start a new line every 40 entries
        if (i % 40 == 0) {
            if (offset > 0) {
                DEBUG_PRINTF("%s\r\n", line);
            }
            offset = snprintf(line, MAX_DEBUG_MSG_LEN, "307 Time: %lu ms Seq: %lu ",
                             PositionLog[index].runtime,
                             PositionLog[index].entryCount);
        }

        if (offset < MAX_DEBUG_MSG_LEN - 5) {
            offset += snprintf(line + offset, MAX_DEBUG_MSG_LEN - offset, " %d", currentPos);
        }
    }

    if (offset > 0) {
        DEBUG_PRINTF("%s\r\n", line);
    }

    // Advance tailPointer to headPointer and clear bufferFull
    portENTER_CRITICAL(&positionLogMux);
    tailPointer = headPointer;
    bufferFull = false;
    portEXIT_CRITICAL(&positionLogMux);
}

//****************************************
// Add entry to ring buffer
//****************************************
void glfLogPositionData(uint32_t positionCounter, uint8_t PT0) {
    // Validate entry count outside critical section for debugging
    uint32_t prevEntryCount = 0;
    bool countError = false;

    portENTER_CRITICAL(&positionLogMux);

    // Check if this is not the first entry
    if (headPointer != 0 || bufferFull) {
        // Get previous entry index
        int prevIndex = (headPointer - 1 + LogSize) % LogSize;
        prevEntryCount = PositionLog[prevIndex].entryCount;
        // Check for error but don't print inside critical section
        // countError = (positionCounter != prevEntryCount + 1);
    }

    // Store the new entry
    PositionLog[headPointer].runtime = glfRunTime;
    PositionLog[headPointer].entryCount = positionCounter;
    PositionLog[headPointer].position = PT0;

   // DEBUG_PRINTF("001 PositionLog: %lu ms Seq %lu Num %lu %d\r\n", glfRunTime, positionCounter, prevEntryCount, PT0);

    // Save old pointers for validation
    int oldHeadPointer = headPointer;

    // Advance head pointer and update tail pointer if buffer is full.
    headPointer = (headPointer + 1) % LogSize;

    // If buffer is full, advance tail pointer
    if (bufferFull) {
        tailPointer = headPointer;
    }

    // Check if buffer became full
    if (headPointer == tailPointer && !bufferFull) {
        bufferFull = true;
        DEBUG_PRINTF("800 Buffer rollover %d\r\n", PT0);
    }

    // Validate pointer updates
    int expectedHeadPointer = (oldHeadPointer + 1) % LogSize;
    bool headError = (headPointer != expectedHeadPointer);
    bool tailError = (bufferFull && tailPointer != headPointer);

    portEXIT_CRITICAL(&positionLogMux);
     //was getSerialPort->printf, but that can cause issues if called from an ISR or if the serial port is not thread-safe.
     //Instead, we set a debug message and flag for printing in the main loop on Core 0.

    // Print entry count error outside critical section
    // if (countError) {     //was getSerialPort->printf, but that can cause issues if called from an ISR or if the serial port is not thread-safe. Instead, we set a debug message and flag for printing in the main loop on Core 0.
    //    DEBUG_PRINTF("002 entryCount error, previous entry %lu now count %lu and new entry %u\r\n",
    //                          prevEntryCount, positionCounter, PT0);
    // }

    // Print validation errors outside critical section to avoid holding spinlock during slow printf
    if (headError) {
        DEBUG_PRINTF("003 Pointer validation error: headPointer=%d, expected=%d\r\n",
                              headPointer, expectedHeadPointer);
    }
    if (tailError) {
        DEBUG_PRINTF("004 Pointer validation error: buffer full but tailPointer=%d, headPointer=%d\r\n",
                              tailPointer, headPointer);
    }

    // Advance TriggerCounter only when Trigger is active. The actual test and
    // printing/dump will be performed on Core 0 by calling
    // handlePositionLogCore0() from the Core 0 loop. This keeps logging fast
    // on Core 1 and moves slow printing operations to Core 0.
    // Use a brief critical section to atomically check and update trigger state
    portENTER_CRITICAL(&positionLogMux);
    if (Trigger || HaltingTrigger) {                             // this counts positions after trigger
        TriggerCounter = TriggerCounter + 1;
        
        // If we just set a new trigger (PT0=9 marker, now handled by caller or removed),
        // we could mark it here if we wanted, but we rely on glfLogPositionData being called with PT0=9 if desired.
    }
    portEXIT_CRITICAL(&positionLogMux);
}

//****************************************
// Simple test routine to exercise the position log trigger/dump
// Call testPositionLogRoutine(n) from setup() or serial command to run.
//****************************************
void testPositionLogRoutine(int entries) {
    DEBUG_PRINTF("705 Starting PositionLog test: %d entries\r\n", entries);
    // Reset state and set trigger
    cancelPositionLogTrigger();
    bool ok = setPositionLogTrigger(entries);
    if (!ok) {
        DEBUG_PRINTF("706 PositionLog: unable to set trigger (already active, %lu delay=%d)\r\n",
            glfRunTime, TriggerDelay);
    }

    for (int i = 0; i < entries; i++) {
        // Use a small delay to let other tasks run; also mimics real sampling cadence
        glfLogPositionData(i + 1, (uint8_t)(i & 0xFF));
        delay(1);
    }

    DEBUG_PRINTF("707 PositionLog test finished %lu\r\n", glfRunTime);

}


// This function is intended to be called from Core 0 (for example from
// loopCore0()). It checks the trigger state and performs the actual
// dump/printing. The printed count accumulates across multiple dump calls.
void handlePositionLogCore0() {
    bool triggerActive;
    
    // Check if trigger is active
    portENTER_CRITICAL(&positionLogMux);
    triggerActive = Trigger || HaltingTrigger;
    portEXIT_CRITICAL(&positionLogMux);

    if (!triggerActive) return;

    // Print as much as available from the buffer
    int to_print = dumpPositionLogBuffer();

    if (to_print > 0) {
        portENTER_CRITICAL(&positionLogMux);
        TriggerPrintedTotal += to_print;
        portEXIT_CRITICAL(&positionLogMux);
    }

    // Check if we have captured and printed enough entries after the trigger
    portENTER_CRITICAL(&positionLogMux);
    bool captureComplete = (TriggerCounter >= TriggerRequestedCount);
    portEXIT_CRITICAL(&positionLogMux);

    // If we have captured enough and the buffer is empty (to_print == 0 means dumpPositionLogBuffer found nothing more),
    // or if the robot is halted, then reset.
    extern R4A_ROBOT robot;
    if ((captureComplete || !r4aRobotIsRunning(&robot)) && to_print == 0) {
        int finalRequestedCount = 0;
        // We've printed all entries and either capture is complete or the robot is not running; clear trigger
        portENTER_CRITICAL(&positionLogMux);
        finalRequestedCount = TriggerRequestedCount;
        Trigger = false;
        HaltingTrigger = false;
        TriggerCounter = 0;
        TriggerPrintedTotal = 0;
        TriggerDelay = 0;
        TriggerRequestedCount = 0;
        portEXIT_CRITICAL(&positionLogMux);
        
        if (captureComplete) {
            DEBUG_PRINTF("501 Dump complete after delay %d\r\n", finalRequestedCount);
        } else {
            DEBUG_PRINTF("500 Dump complete and robot halted\r\n");
        }
    }
}

