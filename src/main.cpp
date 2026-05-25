#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <semphr.h>
#include "projdefs.h"

// =============================================================================
// BOARD STATE
// =============================================================================

/**
 * Represents the overall operational state of the board.
 * Stored as uint8_t to minimise RAM usage on AVR targets.
 */
enum class BoardState : uint8_t {
    boardInit    = 0,
    boardActive  = 1,
    boardTimeout = 2,
    boardFault   = 3
};

/**
 * Global board state variable, shared across tasks.
 * Protected by xBoardStateMutex for all cross-task access.
 */
volatile BoardState gBoardState = BoardState::boardInit;

/**
 * Mutex for gBoardState.
 * Always acquire before reading or writing gBoardState from a task context.
 */
SemaphoreHandle_t xBoardStateMutex;

// =============================================================================
// SIGNALLING PRIMITIVES
// =============================================================================

/**
 * xFaultSemaphore — Binary Semaphore
 *
 * One-shot signal that a fault condition has been declared.
 * Given by vTaskFaultMonitor (via declareEstop) when 'E' is received.
 * Taken once by vTaskSendFaultFrame, which then runs its loop forever.
 */
SemaphoreHandle_t xFaultSemaphore;

// =============================================================================
// TASK HANDLES
// =============================================================================

/**
 * Stored so declareEstop() can suspend the control frame reader and
 * notify the estop signals task by handle.
 */
TaskHandle_t xControlFrameTaskHandle = nullptr;
TaskHandle_t xEstopTaskHandle        = nullptr;

// =============================================================================
// ESTOP DECLARATION
// =============================================================================

/**
 * declareEstop()
 *
 * Called by any task that needs to declare an estop condition.
 * Does NOT modify gBoardState — that is the caller's responsibility
 * if a state transition is warranted (e.g. boardFault on a hardware fault).
 *
 * Actions:
 *   1. Notifies vTaskToggleEstopSignals via task notification, unblocking it.
 *   2. Suspends vTaskReadControlFrame — control input is no longer trusted.
 *
 * Task notifications are used in place of an event group to avoid the
 * vTaskSuspendAll() interactions inside xEventGroupWaitBits on AVR targets,
 * which caused a scheduler lockup when multiple tasks blocked on the same
 * event group with portMAX_DELAY.
 *
 * Safe to call from any task context. Not safe to call from an ISR
 * (use vTaskNotifyGiveFromISR / vTaskSuspend is not ISR-safe).
 */
void declareEstop() {
    // Wake the estop signals task — it is blocking on ulTaskNotifyTake()
    if (xEstopTaskHandle != nullptr) {
        xTaskNotifyGive(xEstopTaskHandle);
    }

    // Suspend control frame reader immediately
    if (xControlFrameTaskHandle != nullptr) {
        vTaskSuspend(xControlFrameTaskHandle);
    }
}

// =============================================================================
// FORWARD DECLARATIONS
// =============================================================================

void vTaskSendHeartBeat(void *pvParameters);
void vTaskReadControlFrame(void *pvParameters);
void vTaskToggleEstopSignals(void *pvParameters);
void vTaskFaultMonitor(void *pvParameters);
void vTaskSendFaultFrame(void *pvParameters);

// =============================================================================
// SETUP
// =============================================================================

void setup() {
    Serial.begin(115200);

    // -------------------------------------------------------------------------
    // Synchronisation primitives — must exist before tasks are created.
    // -------------------------------------------------------------------------

    xBoardStateMutex = xSemaphoreCreateMutex();
    if (xBoardStateMutex == nullptr) {
        Serial.println(F("[FATAL] Failed to create board state mutex"));
        for (;;) {}
    }

    xFaultSemaphore = xSemaphoreCreateBinary();
    if (xFaultSemaphore == nullptr) {
        Serial.println(F("[FATAL] Failed to create fault semaphore"));
        for (;;) {}
    }

    // No event group needed — estop signalling is done via task notifications.

    gBoardState = BoardState::boardActive;
    Serial.println(F("[INIT] Board state -> boardActive"));

    // -------------------------------------------------------------------------
    // Task Creation
    // -------------------------------------------------------------------------

    xTaskCreate(
        vTaskSendHeartBeat,
        "HeartBeat",
        64,
        nullptr,
        3,
        nullptr
    );

    xTaskCreate(
        vTaskReadControlFrame,
        "ControlRead",
        64,
        nullptr,
        3,
        &xControlFrameTaskHandle
    );

    xTaskCreate(
        vTaskFaultMonitor,
        "FaultMonitor",
        96,
        nullptr,
        3,
        nullptr
    );

    xTaskCreate(
        vTaskSendFaultFrame,
        "FaultFrame",
        128,
        nullptr,
        3,
        nullptr
    );

    xTaskCreate(
        vTaskToggleEstopSignals,
        "Estop",
        64,
        nullptr,
        3,
        &xEstopTaskHandle   // Handle stored so declareEstop() can notify it
    );
}

void loop() {
    // Intentionally empty — FreeRTOS scheduler owns execution after setup().
}

// =============================================================================
// STACK OVERFLOW HOOK
// =============================================================================

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName) {
    (void) xTask;
    Serial.print(F("[FATAL] Stack overflow in task: "));
    Serial.println(pcTaskName);
    Serial.flush();
    for (;;) {}
}

// =============================================================================
// TASKS
// =============================================================================

/**
 * vTaskSendHeartBeat
 *
 * Sends a periodic heartbeat at 5Hz (200ms / 20 ticks).
 * Runs unconditionally — unaffected by estop or fault state.
 */
void vTaskSendHeartBeat(void *pvParameters) {
    for (;;) {
        Serial.println(F("[HB] HeartBeat"));
        vTaskDelay(20);
    }
}

/**
 * vTaskReadControlFrame
 *
 * Reads incoming control frames at 5Hz (200ms / 20 ticks).
 *
 * A non-fault estop (commanded by the driver) is handled here by calling
 * declareEstop() directly. This suspends this task on its next scheduler
 * tick — it will not run again after giving the notification.
 *
 * A fault-triggered estop suspends this task externally via declareEstop()
 * called from vTaskFaultMonitor — no self-check needed here.
 *
 * In either case this task ends up suspended cleanly without needing to
 * poll any shared flags.
 */
void vTaskReadControlFrame(void *pvParameters) {
    for (;;) {
        Serial.println(F("[CTRL] Read Control Frame"));

        // Simulate a driver-commanded estop on receipt of 'S'
        if (Serial.available() > 0) {
            const char c = Serial.read();
            if (c == 'S' || c == 's') {
                Serial.println(F("[CTRL] Driver estop commanded."));
                declareEstop();
                // declareEstop() suspends this task — execution stops here.
            }
        }

        vTaskDelay(20);
    }
}

/**
 * vTaskToggleEstopSignals
 *
 * Blocks at startup on a task notification. Consumes no CPU until estop
 * is declared by any path (fault or driver command).
 *
 * ulTaskNotifyTake() with pdTRUE clears the notification value on exit,
 * acting like taking a binary semaphore. portMAX_DELAY means it waits
 * forever — no polling, no busy wait.
 *
 * Once unblocked it runs its loop at 1Hz (1000ms / 100 ticks) forever.
 * In a real system this would drive hardware estop output signals.
 */
void vTaskToggleEstopSignals(void *pvParameters) {
    // Block indefinitely until declareEstop() calls xTaskNotifyGive()
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    Serial.println(F("[ESTOP] Estop active — toggling estop signals."));

    for (;;) {
        Serial.println(F("[ESTOP] Toggle Estop Signals"));
        vTaskDelay(100);
    }
}

/**
 * vTaskFaultMonitor
 *
 * Monitors for fault conditions. Typing 'E' over Serial simulates a fault.
 *
 * On fault:
 *   1. Transitions gBoardState to boardFault under mutex.
 *   2. Calls declareEstop() — notifies estop task, suspends control reader.
 *   3. Gives xFaultSemaphore — unblocks vTaskSendFaultFrame.
 *   4. Deletes itself — fault is latched, no further monitoring needed.
 *
 * State transition lives here, not in declareEstop(), because a driver-
 * commanded estop does not constitute a board fault.
 */
void vTaskFaultMonitor(void *pvParameters) {
    for (;;) {
        if (Serial.available() > 0) {
            const char c = Serial.read();

            if (c == 'E' || c == 'e') {
                Serial.println(F("[FAULT] Fault declared! Transitioning to boardFault."));

                if (xSemaphoreTake(xBoardStateMutex, portMAX_DELAY) == pdTRUE) {
                    gBoardState = BoardState::boardFault;
                    xSemaphoreGive(xBoardStateMutex);
                }

                // Declare estop — suspends control reader, wakes estop task
                declareEstop();

                // Signal fault frame task to start broadcasting
                xSemaphoreGive(xFaultSemaphore);
                Serial.println(F("[FAULT] Fault semaphore given."));

                vTaskDelete(nullptr);
            }
        }

        vTaskDelay(5);
    }
}

/**
 * vTaskSendFaultFrame
 *
 * Blocks at startup on xFaultSemaphore.
 * Unblocked only when vTaskFaultMonitor gives the semaphore after a fault.
 *
 * Broadcasts fault frames at 2Hz (500ms / 50 ticks).
 * Reads gBoardState under mutex for inclusion in each frame.
 *
 * Note: estop is already declared before this task unblocks, so there is
 * no need to call declareEstop() here.
 */
void vTaskSendFaultFrame(void *pvParameters) {
    xSemaphoreTake(xFaultSemaphore, portMAX_DELAY);

    Serial.println(F("[FAULT FRAME] Fault semaphore taken — starting fault frame broadcast."));

    for (;;) {
        BoardState currentState;
        if (xSemaphoreTake(xBoardStateMutex, portMAX_DELAY) == pdTRUE) {
            currentState = gBoardState;
            xSemaphoreGive(xBoardStateMutex);
        }

        Serial.print(F("[FAULT FRAME] BoardState="));
        Serial.println(static_cast<uint8_t>(currentState));

        vTaskDelay(50);
    }
}