//
// Created by Eugene Chang on 04/06/26.
// Ring buffer implementation for Position logging
//

#include "PositionLog.h"
// Use GCC atomic builtins for a lightweight spinlock (no FreeRTOS dependency)

//****************************************
// Ring Buffer Configuration
//****************************************
#define LogSize 600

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
static portMUX_TYPE positionLogMux = portMUX_INITIALIZER_UNLOCKED;

//****************************************
// Trigger Variables
// Set Trigger before a problem spot
// Set TriggerDelay to wait for robot to pass the problem spot for N readings and then dump the buffer
//****************************************
volatile bool Trigger = false;      // Trigger is set in 1seeTrack.ino
int TriggerSensitivity = 3;        // number of sequential 7s to trigger
volatile int TriggerDelay = 0;  // Number of entries to wait before dump (0 to LogSize)
volatile int TriggerCounter = 0;  // Count entries since trigger was set
                                  // Dump buffer with TriggerDelay = TriggerCounter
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
    TriggerDelay = 0;
    TriggerCounter = 0;
    TriggerPrintedTotal = 0;

    // Ensure portMUX is in unlocked state (initializer already does this)
    // no runtime init required
}

//****************************************
// Set trigger for delayed dump
//****************************************
bool setPositionLogTrigger(int delay, bool force) {
    bool triggerAlreadySet = false;
    int currentDelay = 0;

    // Check trigger state under lock
    portENTER_CRITICAL(&positionLogMux);
    triggerAlreadySet = Trigger;
    currentDelay = TriggerDelay;
    portEXIT_CRITICAL(&positionLogMux);

    // If a trigger is already active, ignore repeated requests unless 'force' is true.
    if (triggerAlreadySet && !force) {
        // Defer printing to Core 0: set DebugMsg and flag for printing there
        snprintf((char*)DebugMsg, sizeof(DebugMsg), "PositionLog: trigger already set (delay=%d), ignoring new trigger\r\n", currentDelay);
        DebugMsgFlag = true;
        return false;
    }

    // Clamp delay to valid range
    if (delay < 0)
        delay = 0;
    if (delay > LogSize)
        delay = LogSize;

    portENTER_CRITICAL(&positionLogMux);
    Trigger = true;
    TriggerDelay = delay;    // number of positions to dump after trigger
    TriggerCounter = 0;      // start counting positions until a dump
    portEXIT_CRITICAL(&positionLogMux);

    DEBUG_PRINTF("PositionLog: trigger set (delay=%d)\r\n", delay);

    return true;
}

//****************************************
// Cancel/reset trigger
//****************************************
void cancelPositionLogTrigger() {
    portENTER_CRITICAL(&positionLogMux);
    Trigger = false;
    TriggerCounter = 0;
    tailPointer = headPointer;
    portEXIT_CRITICAL(&positionLogMux);

    DEBUG_PRINTF("PositionLog: trigger cancelled\r\n");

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
    // Trigger is set
    // dumpPositionLogBuffer assumes TriggerDelay contains the number of entries to print

    // Calculate number of entries to print
    int toPrint = TriggerDelay;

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
    startIndex = tailPointer;
    portEXIT_CRITICAL(&positionLogMux);

    // Clamp toPrint to the number of available entries
    if (toPrint > available)
        toPrint = available;

    // If nothing to print, exit
    if (toPrint <= 0) {
        return 0;
    }

    // Print in lines of 40 entries
    for (int i = 0; i < toPrint; i += 40) {
        int lineCount = (toPrint - i < 40) ? toPrint - i: 40;

        // Print the runtime of the first entry in this line
        // Print the entryCount of the first entry in this line
        int firstIndex = (startIndex + i) % LogSize;
        DEBUG_PRINTF("Time: %lu ms ", PositionLog[firstIndex].runtime);
        DEBUG_PRINTF("Seq: %lu ", PositionLog[firstIndex].entryCount);

        // Print 40 positions (or remaining if less than 40)
        for (int j = 0; j < lineCount; j++) {
            int index = (startIndex + i + j) % LogSize;
            DEBUG_PRINTF(" %d", PositionLog[index].position);
        }
        DEBUG_PRINTF("\r\n");
    }

    // Update tailPointer and clear bufferFull if we removed entries
    portENTER_CRITICAL(&positionLogMux);
    tailPointer = (tailPointer + toPrint) % LogSize;
    // After removing entries the buffer cannot be full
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
        DEBUG_PRINTF("PositionLog: no entries to dump %lu ms\r\n", glfRunTime);
        return;
    }

    // Print in lines of 40 entries
    for (int i = 0; i < toPrint; i += 40) {
        int lineCount = (toPrint - i < 40) ? toPrint - i : 40;

        int firstIndex = (startIndex + i) % LogSize;
        DEBUG_PRINTF("Time: %lu ms ", PositionLog[firstIndex].runtime);
        DEBUG_PRINTF("Seq: %lu ", PositionLog[firstIndex].entryCount);

        for (int j = 0; j < lineCount; j++) {
            int index = (startIndex + i + j) % LogSize;
            DEBUG_PRINTF(" %d", PositionLog[index].position);
        }
        DEBUG_PRINTF("\r\n");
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
        countError = (positionCounter != prevEntryCount + 1);
    }

    // Store the new entry
    PositionLog[headPointer].runtime = glfRunTime;
    PositionLog[headPointer].entryCount = positionCounter;
    PositionLog[headPointer].position = PT0;

    DEBUG_PRINTF("PositionLog: %lu ms %lu Seq %lu %d\r\n", glfRunTime, positionCounter, prevEntryCount, PT0);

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
    }

    // Validate pointer updates
    int expectedHeadPointer = (oldHeadPointer + 1) % LogSize;
    bool headError = (headPointer != expectedHeadPointer);
    bool tailError = (bufferFull && tailPointer != headPointer);

    portEXIT_CRITICAL(&positionLogMux);
     //was getSerialPort->printf, but that can cause issues if called from an ISR or if the serial port is not thread-safe.
     //Instead, we set a debug message and flag for printing in the main loop on Core 0.

    // Print entry count error outside critical section
    if (countError) {     //was getSerialPort->printf, but that can cause issues if called from an ISR or if the serial port is not thread-safe. Instead, we set a debug message and flag for printing in the main loop on Core 0.
        DEBUG_PRINTF("entryCount error, previous entry %lu now count %lu and new entry %u\r\n",
                              prevEntryCount, positionCounter, PT0);
    }

    // Print validation errors outside critical section to avoid holding spinlock during slow printf
    if (headError) {
        DEBUG_PRINTF("Pointer validation error: headPointer=%d, expected=%d\r\n",
                              headPointer, expectedHeadPointer);
    }
    if (tailError) {
        DEBUG_PRINTF("Pointer validation error: buffer full but tailPointer=%d, headPointer=%d\r\n",
                              tailPointer, headPointer);
    }

    // Advance TriggerCounter only when Trigger is active. The actual test and
    // printing/dump will be performed on Core 0 by calling
    // handlePositionLogCore0() from the Core 0 loop. This keeps logging fast
    // on Core 1 and moves slow printing operations to Core 0.
    // Use a brief critical section to atomically check and update trigger state
    portENTER_CRITICAL(&positionLogMux);
    if (Trigger) {
        TriggerCounter = TriggerCounter + 1;
    }
    portEXIT_CRITICAL(&positionLogMux);
}

//****************************************
// Simple test routine to exercise the position log trigger/dump
// Call testPositionLogRoutine(n) from setup() or serial command to run.
//****************************************
void testPositionLogRoutine(int entries) {
    getSerialPort->printf("Starting PositionLog test: %d entries\r\n", entries);
    // Reset state and set trigger
    cancelPositionLogTrigger();
    bool ok = setPositionLogTrigger(entries);
    if (!ok) {
        getSerialPort->printf("PositionLog: unable to set trigger (already active, delay=%d)\r\n", TriggerDelay);
    }

    for (int i = 0; i < entries; i++) {
        // Use a small delay to let other tasks run; also mimics real sampling cadence
        glfLogPositionData(i + 1, (uint8_t)(i & 0xFF));
        delay(1);
    }

    getSerialPort->printf("PositionLog test finished\r\n");
}

// Force trigger helper: overwrites any existing trigger
bool forcePositionLogTrigger(int delay) {
    return setPositionLogTrigger(delay, true);
}

// This function is intended to be called from Core 0 (for example from
// loopCore0()). It checks the trigger state and performs the actual
// dump/printing when TriggerCounter reaches TriggerDelay. The printed count
// accumulates across multiple dump calls. When the buffer is exhausted but
// the cumulative total has not yet reached TriggerDelay, a waiting message
// is printed. The challenge is stopped only after the cumulative total
// reaches TriggerDelay.
void handlePositionLogCore0() {
    int counterSnapshot;
    int delaySnapshot;
    bool triggerActive;

    // Snapshot trigger values under lock
    portENTER_CRITICAL(&positionLogMux);
    triggerActive = Trigger;
    counterSnapshot = TriggerCounter;   // This is the count down to trigger time.
    delaySnapshot = TriggerDelay;     // This is the Snapshot value to trigger dump.
    portEXIT_CRITICAL(&positionLogMux);

    if (!triggerActive) return;

    if (counterSnapshot >= delaySnapshot) {
        // Perform the dump on Core 0
        int printed = dumpPositionLogBuffer();    //printed is count down of entries to print

        DEBUG_PRINTF("PositionLog dumpPositionLogBuffer called\r\n");

        // Accumulate the printed count (protected by mutex)
        portENTER_CRITICAL(&positionLogMux);
        TriggerPrintedTotal += printed;
        int cumulativeTotal = TriggerPrintedTotal;
        portEXIT_CRITICAL(&positionLogMux);

        if (printed > 0) {
            DEBUG_PRINTF("PositionLog: dumped %d entries (cumulative: %d/%d)\r\n",
                         printed, cumulativeTotal, delaySnapshot);
        } else {
            DEBUG_PRINTF("PositionLog: buffer empty, no entries to dump\r\n");

        }

        // Check if cumulative total has reached the target
        if (cumulativeTotal >= delaySnapshot) {
            // We've printed enough entries cumulatively; clear trigger and stop challenge
            portENTER_CRITICAL(&positionLogMux);
            Trigger = false;
            TriggerCounter = 0;
            TriggerPrintedTotal = 0;
            portEXIT_CRITICAL(&positionLogMux);
            challengeStop();
            return;
        } else {
            // Printed some entries but not enough cumulatively.
            // Reset counter and keep trigger active so position logging continues.
            portENTER_CRITICAL(&positionLogMux);
            TriggerCounter = 0;
            portEXIT_CRITICAL(&positionLogMux);
            int remaining = delaySnapshot - cumulativeTotal;
            // getSerialPort->printf("Waiting for %d more entries\r\n", remaining);
            DEBUG_PRINTF("Waiting for %d more entries\r\n", remaining);
        }
    } else {
        // Not yet reached the trigger count threshold
        // getSerialPort->printf("Waiting for %d more entries\r\n", delaySnapshot - counterSnapshot);
        DEBUG_PRINTF("Waiting for %d more entries\r\n", delaySnapshot - counterSnapshot);
    }
}

