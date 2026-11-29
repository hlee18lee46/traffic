
#include <Arduino.h>
#include <Arduino_FreeRTOS.h>
#include <task.h>
#include <queue.h>
#include <semphr.h>
#include <Servo.h>

// =====================================================
// HARDWARE PINS
// =====================================================

const int ROAD_RED = 2;
const int ROAD_GREEN = 3;

const int BUZZER_PIN = 8;
const int SERVO_PIN = 9;

const int TRIG_A = 22;
const int ECHO_A = 23;

const int TRIG_B = 24;
const int ECHO_B = 25;

// =====================================================
// CONFIGURATION
// =====================================================

const float THRESHOLD = 8.0;

const int GATE_OPEN = 90;
const int GATE_CLOSED = 0;

const unsigned long YELLOW_TIME = 2000;
const unsigned long OPENING_TIME = 1000;

// =====================================================
// FREERTOS OBJECTS
// =====================================================

QueueHandle_t sensorQueue;
QueueHandle_t gateQueue;
QueueHandle_t lightQueue;
QueueHandle_t buzzerQueue;
QueueHandle_t loggerQueue;

SemaphoreHandle_t serialMutex;

Servo roadGate;

// =====================================================
// SYSTEM STATES
// =====================================================

enum CrossingState {
    STATE_GREEN,
    STATE_YELLOW,
    STATE_RED,
    STATE_OPENING
};

enum LightColor {
    LIGHT_GREEN,
    LIGHT_YELLOW,
    LIGHT_RED
};

struct SensorData {
    float distanceA;
    float distanceB;

    bool detectedA;
    bool detectedB;
};

struct LogData {
    float distanceA;
    float distanceB;
    CrossingState state;
};

// =====================================================
// ULTRASONIC FUNCTION
// =====================================================

float measureDistance(int trigPin, int echoPin) {

    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);

    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);

    digitalWrite(trigPin, LOW);

    unsigned long duration =
        pulseIn(echoPin, HIGH, 30000);

    if (duration == 0) {
        return -1;
    }

    return duration * 0.0343 / 2.0;
}

// =====================================================
// COMMAND FUNCTIONS
// =====================================================

void setGate(int angle) {
    xQueueOverwrite(gateQueue, &angle);
}

void setLight(LightColor color) {
    xQueueOverwrite(lightQueue, &color);
}

void setBuzzer(bool enabled) {
    xQueueOverwrite(buzzerQueue, &enabled);
}

void printMessage(const __FlashStringHelper* message) {

    if (xSemaphoreTake(
        serialMutex, 0
    ) == pdTRUE) {

        Serial.println(message);

        xSemaphoreGive(serialMutex);
    }
}

// =====================================================
// TASK 1: SENSOR TASK
// Priority: 3
// =====================================================

void SensorTask(void *pvParameters) {

    SensorData data;

    TickType_t lastWakeTime =
        xTaskGetTickCount();

    for (;;) {

        // Read Sensor A
        data.distanceA =
            measureDistance(TRIG_A, ECHO_A);

        // Prevent ultrasonic interference
        vTaskDelay(pdMS_TO_TICKS(60));

        // Read Sensor B
        data.distanceB =
            measureDistance(TRIG_B, ECHO_B);

        data.detectedA =
            data.distanceA >= 2 &&
            data.distanceA < THRESHOLD;

        data.detectedB =
            data.distanceB >= 2 &&
            data.distanceB < THRESHOLD;

        // Publish latest sensor readings
        xQueueOverwrite(sensorQueue, &data);

        // Periodic sensor sampling
        vTaskDelayUntil(
            &lastWakeTime,
            pdMS_TO_TICKS(200)
        );
    }
}

// =====================================================
// TASK 2: CROSSING CONTROL TASK
// Priority: 4
// =====================================================

void CrossingTask(void *pvParameters) {

    SensorData data;

    CrossingState state = STATE_GREEN;

    bool trainReachedB = false;

    TickType_t stateStartTime = 0;

    // Initial commands
    setGate(GATE_OPEN);
    setLight(LIGHT_GREEN);
    setBuzzer(false);

    for (;;) {

        // Block until sensor data arrives
        if (xQueueReceive(
            sensorQueue,
            &data,
            portMAX_DELAY
        ) == pdTRUE) {

            TickType_t now =
                xTaskGetTickCount();

            bool bothClear =
                data.distanceA >= THRESHOLD &&
                data.distanceB >= THRESHOLD;

            switch (state) {

                // -------------------------------------
                // NORMAL ROAD TRAFFIC
                // -------------------------------------

                case STATE_GREEN:

                    if (data.detectedA) {

                        setLight(LIGHT_YELLOW);

                        trainReachedB =
                            data.detectedB;

                        stateStartTime = now;

                        state = STATE_YELLOW;

                        printMessage(
                            F("TRAIN APPROACHING")
                        );
                    }

                    break;

                // -------------------------------------
                // YELLOW WARNING
                // -------------------------------------

                case STATE_YELLOW:

                    if (data.detectedB) {
                        trainReachedB = true;
                    }

                    if ((TickType_t)(
                        now - stateStartTime
                    ) >= pdMS_TO_TICKS(YELLOW_TIME)) {

                        setLight(LIGHT_RED);
                        setGate(GATE_CLOSED);
                        setBuzzer(true);

                        state = STATE_RED;

                        printMessage(
                            F("GATE CLOSE COMMAND")
                        );
                    }

                    break;

                // -------------------------------------
                // TRAIN CROSSING
                // -------------------------------------

                case STATE_RED:

                    if (data.detectedB) {
                        trainReachedB = true;
                    }

                    if (trainReachedB && bothClear) {

                        setGate(GATE_OPEN);

                        stateStartTime = now;

                        state = STATE_OPENING;

                        printMessage(
                            F("GATE OPENING")
                        );
                    }

                    break;

                // -------------------------------------
                // GATE REOPENING
                // -------------------------------------

                case STATE_OPENING:

                    if (!bothClear) {

                        setGate(GATE_CLOSED);

                        trainReachedB =
                            data.detectedB ||
                            (!data.detectedA &&
                             trainReachedB);

                        state = STATE_RED;

                        printMessage(
                            F("GATE RECLOSING")
                        );
                    }

                    else if ((TickType_t)(
                        now - stateStartTime
                    ) >= pdMS_TO_TICKS(OPENING_TIME)) {

                        setLight(LIGHT_GREEN);
                        setBuzzer(false);

                        trainReachedB = false;

                        state = STATE_GREEN;

                        printMessage(
                            F("GATE OPEN COMMAND COMPLETE")
                        );
                    }

                    break;
            }

            // Send system status to LoggerTask
            LogData logData;

            logData.distanceA = data.distanceA;
            logData.distanceB = data.distanceB;
            logData.state = state;

            xQueueOverwrite(
                loggerQueue,
                &logData
            );
        }
    }
}

// =====================================================
// TASK 3: GATE TASK
// Priority: 3
// =====================================================

void GateTask(void *pvParameters) {

    int angle;

    for (;;) {

        if (xQueueReceive(
            gateQueue,
            &angle,
            portMAX_DELAY
        ) == pdTRUE) {

            roadGate.write(angle);
        }
    }
}

// =====================================================
// TASK 4: TRAFFIC LIGHT TASK
// Priority: 2
// =====================================================

void LightTask(void *pvParameters) {

    LightColor color;

    for (;;) {

        if (xQueueReceive(
            lightQueue,
            &color,
            portMAX_DELAY
        ) == pdTRUE) {

            switch (color) {

                case LIGHT_GREEN:

                    digitalWrite(ROAD_RED, LOW);
                    digitalWrite(ROAD_GREEN, HIGH);

                    break;

                case LIGHT_YELLOW:

                    digitalWrite(ROAD_RED, HIGH);
                    digitalWrite(ROAD_GREEN, HIGH);

                    break;

                case LIGHT_RED:

                    digitalWrite(ROAD_RED, HIGH);
                    digitalWrite(ROAD_GREEN, LOW);

                    break;
            }
        }
    }
}

// =====================================================
// TASK 5: BUZZER TASK
// Priority: 2
// =====================================================

void BuzzerTask(void *pvParameters) {

    bool enabled;

    for (;;) {

        if (xQueueReceive(
            buzzerQueue,
            &enabled,
            portMAX_DELAY
        ) == pdTRUE) {

            if (enabled) {

                tone(BUZZER_PIN, 1000);

            } else {

                noTone(BUZZER_PIN);
            }
        }
    }
}

// =====================================================
// TASK 6: LOGGER TASK
// Priority: 1
// =====================================================

void LoggerTask(void *pvParameters) {

    LogData data;

    for (;;) {

        if (xQueueReceive(
            loggerQueue,
            &data,
            portMAX_DELAY
        ) == pdTRUE) {

            if (xSemaphoreTake(
                serialMutex,
                portMAX_DELAY
            ) == pdTRUE) {

                Serial.print(F("Sensor A: "));
                Serial.print(data.distanceA);

                Serial.print(F(" cm | Sensor B: "));
                Serial.print(data.distanceB);

                Serial.print(F(" cm | State: "));

                switch (data.state) {

                    case STATE_GREEN:
                        Serial.println(F("GREEN"));
                        break;

                    case STATE_YELLOW:
                        Serial.println(F("YELLOW"));
                        break;

                    case STATE_RED:
                        Serial.println(F("RED"));
                        break;

                    case STATE_OPENING:
                        Serial.println(F("OPENING"));
                        break;
                }

                xSemaphoreGive(serialMutex);
            }

            vTaskDelay(pdMS_TO_TICKS(500));
        }
    }
}

// =====================================================
// SETUP
// =====================================================

void setup() {

    Serial.begin(9600);

    // Hardware initialization
    pinMode(ROAD_RED, OUTPUT);
    pinMode(ROAD_GREEN, OUTPUT);

    pinMode(BUZZER_PIN, OUTPUT);

    pinMode(TRIG_A, OUTPUT);
    pinMode(ECHO_A, INPUT);

    pinMode(TRIG_B, OUTPUT);
    pinMode(ECHO_B, INPUT);

    roadGate.attach(SERVO_PIN);

    // Initial hardware state
    roadGate.write(GATE_OPEN);

    digitalWrite(ROAD_RED, LOW);
    digitalWrite(ROAD_GREEN, HIGH);

    noTone(BUZZER_PIN);

    // Create queues
    sensorQueue =
        xQueueCreate(1, sizeof(SensorData));

    gateQueue =
        xQueueCreate(1, sizeof(int));

    lightQueue =
        xQueueCreate(1, sizeof(LightColor));

    buzzerQueue =
        xQueueCreate(1, sizeof(bool));

    loggerQueue =
        xQueueCreate(1, sizeof(LogData));

    // Create mutex
    serialMutex = xSemaphoreCreateMutex();

    // Check allocation
    if (!sensorQueue ||
        !gateQueue ||
        !lightQueue ||
        !buzzerQueue ||
        !loggerQueue ||
        !serialMutex) {

        Serial.println(F("RTOS allocation failed"));

        digitalWrite(ROAD_RED, HIGH);
        digitalWrite(ROAD_GREEN, LOW);
        roadGate.write(GATE_CLOSED);
        tone(BUZZER_PIN, 1000);

        while (true) {}
    }

    // Create RTOS tasks
    BaseType_t result = pdPASS;

    if (xTaskCreate(
        SensorTask,
        "Sensor",
        256,
        NULL,
        3,
        NULL
    ) != pdPASS) result = pdFAIL;

    if (xTaskCreate(
        CrossingTask,
        "Crossing",
        384,
        NULL,
        4,
        NULL
    ) != pdPASS) result = pdFAIL;

    if (xTaskCreate(
        GateTask,
        "Gate",
        192,
        NULL,
        3,
        NULL
    ) != pdPASS) result = pdFAIL;

    if (xTaskCreate(
        LightTask,
        "Light",
        192,
        NULL,
        2,
        NULL
    ) != pdPASS) result = pdFAIL;

    if (xTaskCreate(
        BuzzerTask,
        "Buzzer",
        192,
        NULL,
        2,
        NULL
    ) != pdPASS) result = pdFAIL;

    if (xTaskCreate(
        LoggerTask,
        "Logger",
        384,
        NULL,
        1,
        NULL
    ) != pdPASS) result = pdFAIL;

    if (result != pdPASS) {

        Serial.println(F("Task creation failed"));

        digitalWrite(ROAD_RED, HIGH);
        digitalWrite(ROAD_GREEN, LOW);
        roadGate.write(GATE_CLOSED);
        tone(BUZZER_PIN, 1000);

        while (true) {}
    }

    Serial.println(F("===================="));
    Serial.println(F("RailRT FreeRTOS Ready"));
    Serial.println(F("===================="));
}

// =====================================================
// EMPTY LOOP
// =====================================================

void loop() {

    // FreeRTOS manages all tasks.
}
