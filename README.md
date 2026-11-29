# RailRT --- Real-Time Railway Crossing System

An Arduino Mega 2560 model railway crossing controller written in C++ using FreeRTOS. RailRT coordinates train detection, road traffic signaling, servo gate actuation and audible warnings through priority-based tasks and inter-task communication.

![RailRT system architecture](images/architecture.png)

## Demo Video

![Wiring](images/traffictrain.png)

https://youtu.be/tVtJ_3ds2PA

## Overview

RailRT demonstrates the migration of a sequential Arduino sketch to an RTOS-based embedded architecture. Two ultrasonic sensors detect a model train approaching and leaving a road crossing. A finite state machine coordinates the road signal, barrier and buzzer.

## Features

-   Six FreeRTOS tasks with four priority levels.
-   Five single-element queues for sensor data, actuator commands and logging.
-   Mutex-protected serial output.
-   Periodic sensor acquisition and event-driven actuator tasks.
-   RGB road signal with green, yellow and red indications.
-   Servo-controlled road barrier and audible warning.
-   Allocation checks for queues, mutex and tasks.

## Hardware

  Component                        Quantity Purpose
  ----------------------------- ----------- -------------------------------------
  Arduino Mega 2560                       1 ATmega2560 controller
  HC-SR04                                 2 Approach and departure detection
  SG90 servo                              1 Road barrier
  Common-cathode RGB LED                  1 Road traffic signal
  220--330 Ω resistor                     2 LED current limiting
  Passive piezo buzzer                    1 Audible warning
  Breadboard and jumper wires     As needed Connections
  Regulated 5 V servo supply              1 Recommended independent servo power

![RailRT wiring overview](images/wiring.png)

  Signal                 Mega pin
  ---------------------- ------------------------------
  RGB red / green        D2 / D3 (separate resistors)
  RGB common / blue      GND / unused
  Buzzer                 D8
  Servo signal           D9
  Sensor A TRIG / ECHO   D22 / D23
  Sensor B TRIG / ECHO   D24 / D25

Connect both sensors to 5 V and GND. Use a common ground between the Arduino and external servo supply; do not tie their positive supply outputs together. Verify the RGB LED pinout before wiring.

## FreeRTOS architecture

  Task             Priority Responsibility
  -------------- ---------- ---------------------------------
  CrossingTask            4 Owns the finite state machine
  SensorTask              3 Samples both ultrasonic sensors
  GateTask                3 Receives servo commands
  LightTask               2 Updates RGB signal
  BuzzerTask              2 Controls audible warning
  LoggerTask              1 Reports readings and state

The ATmega2560 is single-core: tasks run concurrently through scheduling, not in parallel. Actuator tasks block on queues until commands arrive. The controller uses `xQueueOverwrite()` to publish the latest value, and `vTaskDelayUntil()` for periodic sensor sampling. A mutex protects serial output shared by the controller and logger.

## Finite state machine

  ----------------------------------------------------------------------------------------------------------------
  State          Road signal    Gate command   Buzzer         Transition
  -------------- -------------- -------------- -------------- ----------------------------------------------------
  GREEN          Green          Open           Off            Sensor A detects train

  YELLOW         Yellow         Open           Off            2-second warning expires

  RED            Red            Closed         On             B has detected train and both sensors report clear

  OPENING        Red            Open           On             1-second opening interval and both sensors clear
  ----------------------------------------------------------------------------------------------------------------

If clearance is lost during OPENING, the controller commands the gate closed again. Yellow is produced by illuminating the red and green LED channels together.

## Setup and testing

1.  Install Arduino IDE and select **Arduino Mega or Mega 2560**.
2.  Install the AVR-compatible **FreeRTOS** library (Richard Barry / feilipu) and **Servo** library through Library Manager.
3.  Wire the components according to the table and diagram.
4.  Save the RailRT FreeRTOS sketch as `RailRT.ino` in the sketch folder, compile and upload.
5.  Open Serial Monitor at 9600 baud.
6.  Place an object 2--8 cm from sensor A (strictly below 8 cm), then remove it. Verify yellow, followed by red, gate closure and buzzer.
7.  Present an object to sensor B, then remove it. With both sensors reporting valid clear distances, verify gate reopening followed by green and silence.

## Engineering tradeoffs and limitations

-   Initial sensor sampling period: 200 ms; ultrasonic readings are separated by an RTOS delay to reduce interference.
-   `pulseIn()` remains synchronous and can consume CPU time; interrupt-driven echo capture is a future improvement.
-   Single-element queues can overwrite intermediate readings or commands.
-   Task stack sizes and scheduling latency require measurement on the Mega's 8 KB SRAM platform.
-   Separate actuator tasks do not guarantee simultaneous output updates or physical gate position.
-   No-echo readings do not establish clearance; the model may remain closed until valid readings return.
-   The current design assumes one train traveling from A to B, and uses estimated servo travel time rather than position feedback.
-   The integrated RTOS sketch requires compilation and hardware validation. This is an educational model, not a safety-certified railway controller.

## Future improvements

-   Interrupt-driven ultrasonic acquisition and measured execution deadlines.
-   Gate position feedback, sensor fault handling and startup occupancy checks.
-   Bidirectional detection and multiple-train occupancy tracking.
-   Stack high-water-mark monitoring and watchdog supervision.
-   Separate railway signal and automated state-transition tests.

## Technologies

C++ · Arduino Mega 2560 · FreeRTOS · GPIO · PWM/servo control · Ultrasonic sensing · Finite state machines · Queues · Mutexes
