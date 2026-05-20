//
// Created by Eugene Chang on 10/15/25.
//

#ifndef POSITIONLOG_H
#define POSITIONLOG_H

#include <Arduino.h>

extern volatile int positionCounter;
extern uint32_t glfRunTime;
extern portMUX_TYPE positionLogMux;

// Position log API
void glfPositionLogInit();
bool setPositionLogTrigger(int delay, bool force = false);
void cancelPositionLogTrigger();
// Print up to TriggerDelay entries (used by Core 0). Returns the number printed.
int dumpPositionLogBuffer();
void dumpPositionLogContents();
void glfLogPositionData(uint32_t positionCounter, uint8_t PT0);
// Called from Core 0 loop to handle trigger counting and perform dumps/printing
void handlePositionLogCore0();
void testPositionLogRoutine(int entries);
extern volatile int headPointer;
extern volatile int tailPointer;
extern volatile bool Trigger;
extern volatile int TriggerDelay;
extern volatile int TriggerCounter;
extern volatile int TriggerPrintedTotal;  // Cumulative count of entries printed across multiple dump calls
extern int TriggerSensitivity;  // number of sequential 7s to trigger
extern volatile bool DebugMsgFlag;
extern volatile char DebugMsg[100];
// External serial port pointer (declared in 5.ino)
extern Print * getSerialPort;
// Force trigger helper: overwrites any existing trigger
bool forcePositionLogTrigger(int delay);

#endif // POSITIONLOG_H


