
---

# Dynamixel XL430 C Library for STM32

## Overview

This repository provides a lightweight, robust C library for controlling ROBOTIS Dynamixel XL430 smart actuators using the Dynamixel Protocol 2.0. It is specifically designed for STM32 microcontrollers utilizing the Hardware Abstraction Layer (HAL) and supports Half-Duplex UART communication.

Beyond basic servo control, this library includes higher-level kinematics and PID control functions tailored for differential drive mobile robots.

## Features

* **Dynamixel Protocol 2.0 Implementation:** Full support for instruction packet generation, CRC16 calculation, and status packet parsing.
* **Non-Blocking DMA Reception:** Uses interrupt and DMA-based UART reception to prevent blocking during sensor reads.
* **Synchronized Control:** Supports `SYNC WRITE` commands for both position and velocity, ensuring perfectly synchronized movement of multiple motors.
* **Multiple Operating Modes:** Ready-to-use wrappers for Position Control, Extended Position Control, and Velocity Control.
* **Mobile Robot Kinematics:** High-level functions for distance-based movements (mm) and in-place rotations (degrees) based on customizable physical robot dimensions.
* **Custom PID Controller:** Integrated PID loop for precise multi-motor synchronization and trajectory tracking.

## Hardware Setup

To use this library, your STM32 UART peripheral must be configured in **Half-Duplex mode** (single wire TX/RX). You will typically need a direction control buffer (like a 74LVC1G125 or dedicated Dynamixel shield) or connect the STM32 UART TX directly to the Dynamixel DATA line if operating at compatible logic levels.

## Software Dependencies

* **STM32 HAL:** The library relies on `HAL_UART_Transmit`, `HAL_UART_Receive_DMA`, and `HAL_HalfDuplex_EnableTransmitter` / `Receiver`.
* **FreeRTOS / CMSIS (Optional but recommended):** The code currently utilizes `osDelay` for non-blocking delays during EEPROM writes. If you are not using an RTOS, you can replace `osDelay` with `HAL_Delay`.

## Configuration

Before compiling, adjust the physical parameters of your robot in `XL_430.h` to ensure accurate high-level kinematic movements:

```c
#define WHEEL_DIAMETER 47.27f           // Wheel diameter in mm
#define DISTANCE_BEETWEEN_WHEELS 198.3f // Track width in mm
#define TICKS_PER_MM 27.58f             // Calculated ticks per mm
#define TICKS_PER_REV 4096.0f           // Encoder resolution

```

## Quick Start Guide

### 1. Initialization

Pass your configured UART handle to the initialization function.

```c
#include "XL_430.h"

// Assuming huart1 is configured for Half-Duplex UART at 57600 or 1000000 baud
extern UART_HandleTypeDef huart1;

void setup() {
    XL430_Init(&huart1);
    
    // Set both motors to Velocity Mode
    XL430_SetVelocityMode(1);
    XL430_SetVelocityMode(2);
}

```

### 2. Basic Movement

Control individual motors or synchronize them for uniform movement.

```c
// Move a single motor to a specific position (in ticks)
XL430_SetGoalPosition(1, 2048);

// Synchronize two motors to specific velocities
XL430_SetVelocity_Sync(1, 150, 2, 150);

```

### 3. High-Level Robot Control

Use the built-in kinematics and PID configuration to move the robot physical distances.

```c
PID_Config my_pid = { .Kp = 0.5f, .Ki = 0.01f, .Kd = 0.1f, .last_error = 0, .integral = 0 };

// Move the robot forward by 100 mm using PID synchronization
Robot_Move_Forward(100.0f, &my_pid);

// Rotate the robot 90 degrees in place
Robot_Rotate(90.0f, &my_pid);

```

### 4. Reading Data

To read the current position, the library handles the switch between TX and RX over the half-duplex line. Ensure the `HAL_UART_RxCpltCallback` is properly linked in your `main.c` or `stm32fxx_it.c`.

```c
int32_t current_pos = XL430_GetPresentPosition(1);

```

## API Reference Highlights

### Low-Level Register Access

* `void XL430_WriteByte(uint8_t id, uint16_t address, uint8_t value)`
* `void XL430_WriteWord(uint8_t id, uint16_t address, uint16_t value)`
* `void XL430_WriteDWord(uint8_t id, uint16_t address, uint32_t value)`

### Motor Configuration

* `void XL430_SetTorque(uint8_t id, uint8_t enable)`
* `void XL430_SetPositionMode(uint8_t id)`
* `void XL430_SetVelocityMode(uint8_t id)`
* `void XL430_SetExtendedPositionMode(uint8_t id)`

### Action Commands

* `void XL430_SetGoalPosition(uint8_t id, int32_t position)`
* `void XL430_SetGoalVelocity(uint8_t id, uint32_t velocity)`
* `void XL430_SyncWrite_GoalPosition(uint8_t id1, int32_t pos1, uint8_t id2, int32_t pos2)`
* `int32_t XL430_GetPresentPosition(uint8_t id)`

## License

This project is open-source.

---
