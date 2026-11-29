# Polymaze 2026 – Autonomous Maze-Solving Robot (RP2040)

## 📖 Project Overview

This repository contains the firmware and hardware documentation for an autonomous maze-solving robot developed for the **Polymaze 2026 competition**.

The robot is built around the **Raspberry Pi Pico (RP2040)** and combines infrared sensing, PID-based line following, and a two-pass maze-solving algorithm to explore the maze, determine an optimized route, and reach the center in the shortest possible time.

The navigation system uses the **RSLB (Right, Straight, Left, Back)** strategy to prioritize unexplored paths, record the robot's movements, and optimize the route by eliminating dead ends and unnecessary turns.

## 🚀 Key Features

- **Autonomous Maze Exploration:** Explores the maze using the RSLB navigation strategy and records the robot's movements.
- **Two-Pass Solving Algorithm:**
  - **First Pass – Exploration:** Navigates the maze, identifies intersections and dead ends, and stores the movement sequence.
  - **Second Pass – Speed Run:** Executes the optimized route, skipping unnecessary paths to reach the destination faster.
- **PID-Based Line Following:** Uses an 8-channel infrared sensor array for accurate line detection and smooth trajectory correction.
- **Automatic Sensor Calibration:** Calibrates the infrared sensors according to environmental conditions and stores threshold values in EEPROM.
- **Color Detection:** Uses the TCS34725 color sensor to identify specific maze zones and markers.
- **High-Speed Motor Control:** Controls two DC gear motors through the TB6612FNG dual motor driver.

## 🛠️ Hardware Components

| Component          | Description                       |
| ------------------ | --------------------------------- |
| Microcontroller    | Raspberry Pi Pico (RP2040)        |
| Motor Driver       | TB6612FNG Dual H-Bridge           |
| Line Sensors       | 8 × TCRT5000 Infrared Sensors     |
| Analog Multiplexer | CD74HC4067 (16-channel)           |
| Color Sensor       | TCS34725 (I2C)                    |
| Motors             | High-speed micro metal gearmotors |

**Hardware Note:** The custom PCB includes footprints for Time-of-Flight (ToF) sensors. However, these sensors are not currently implemented in the firmware. Line detection and navigation rely entirely on the multiplexed infrared sensor array.

## 📌 Pin Configuration

### 1. Motor Driver – TB6612FNG

| Signal | GPIO | Function                |
| ------ | ---: | ----------------------- |
| AIN1   |   17 | Left motor direction    |
| AIN2   |   18 | Left motor direction    |
| PWMA   |   16 | Left motor speed (PWM)  |
| BIN1   |   20 | Right motor direction   |
| BIN2   |   21 | Right motor direction   |
| PWMB   |   22 | Right motor speed (PWM) |
| STBY   |   19 | Driver standby control  |

### 2. Infrared Sensor Array – CD74HC4067

| Signal |     GPIO |
| ------ | -------: |
| S0     |       10 |
| S1     |       11 |
| S2     |       12 |
| S3     |       13 |
| SIG    | A0 (ADC) |

### 3. Color Sensor – TCS34725

| Signal | GPIO |
| ------ | ---: |
| SDA    |    4 |
| SCL    |    5 |

### 4. User Interface

| Component | GPIO | Function           |
| --------- | ---: | ------------------ |
| Button 1  |    0 | Calibration / Stop |
| Button 2  |    1 | First run – Scan   |
| Button 3  |    2 | Second run – Solve |
| Red LED   |   14 | Status indication  |
| Green LED |   15 | Status indication  |
| Buzzer    |   28 | Audio feedback     |

## 🎮 Operating Instructions

The robot operates through a two-pass solving process.

### Step 1 – Sensor Calibration

1. Place the robot on the starting line.
2. Press **Button 1** to initiate the calibration routine.
3. The robot performs a calibration sweep to measure infrared sensor responses over black and white surfaces.
4. The calibration thresholds are saved to EEPROM.

### Step 2 – Maze Exploration (First Run)

1. Press **Button 2** to start the exploration phase.
2. The robot follows the maze using PID-based line tracking.
3. At intersections, it applies the RSLB navigation strategy.
4. The movement sequence is recorded and optimized as the robot explores the maze.
5. The robot continues until it reaches the destination.

### Step 3 – Optimized Run (Second Run)

1. Return the robot to the starting position.
2. Press **Button 3** to initiate the speed-solving phase.
3. The robot follows the previously optimized route.
4. Dead ends and unnecessary movements are skipped to achieve a faster run.

## 🧠 Navigation Algorithm

The robot uses a two-pass maze-solving approach based on **RSLB (Right, Straight, Left, Back)**.

During exploration, the robot prioritizes directions according to the RSLB rule and stores its decisions in a path array.

Once the destination is reached, the recorded path is simplified to remove unnecessary movements, particularly those associated with dead ends.

During the second run, the robot executes the optimized sequence, reducing exploration time and improving overall navigation speed.


## 🎯 Project Objective

The objective of this project is to design and implement an autonomous mobile robot capable of navigating and solving a maze without human intervention.

The project combines embedded systems programming, sensor integration, motor control, PID regulation, and path-optimization algorithms to develop a robot capable of reliable navigation and high-speed maze solving.

---

**Polymaze 2026 – Autonomous Robotics Project**
Developed for the Polymaze competition.
