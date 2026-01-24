# DC Motor Position and Speed Control using PIC16F1718

This repository contains the implementation of a digital control system for **position and speed control of a DC motor**, developed as part of an academic project and documented in a peer-reviewed paper and a technical report.

The project focuses on the **embedded implementation** of control algorithms on a **PIC16F1718 microcontroller**, integrating sensing, real-time control, actuation via PWM, and user interaction through serial communication and local visualization.

<p align="center">
  <img src="Imagenes/planta-frontal.png" alt="Vista frontal de la planta" width="300">
</p>

---

## 📖 Project Overview

The objective of this project is to design and implement a **deterministic embedded control system** capable of regulating the **position and velocity** of a DC motor under different operating modes.

The system integrates:
- Periodic real-time control execution
- Multiple control strategies (position and velocity)
- Incremental encoder processing
- Analog sensing via ADC
- PWM-based motor actuation
- Serial command interface and LCD-based visualization

The implementation emphasizes **clarity, modularity, and real-time determinism**, making it suitable for both educational use and laboratory experimentation.

---

## ⚙️ Hardware Platform

- **Microcontroller:** PIC16F1718 (8-bit, 8 MHz internal oscillator)
- **Motor:** DC motor from the MF2024 mechanical unit
- **Actuation:** L298N H-bridge driver
- **Sensors:**
  - Incremental quadrature encoder (CHA / CHB)
  - Potentiometer for position measurement
  - Potentiometer for reference input
- **User Interface:**
  - LCD 16×2
  - Status LEDs
  - Push buttons
- **Communication:** UART (via MAX3232)

<p align="center">
  <img src="Imagenes/picd.png" alt="Asignacion de pines" width="600">
</p>

---

## 🧠 Control Architecture

The control system follows a **discrete-time architecture** driven by a **periodic interrupt**:

- **Sampling period:**  
  `Ts ≈ 20 ms` (Timer TMR4)

Each interrupt executes a complete control cycle:
1. Sensor acquisition (ADC + encoder)
2. State update (position and velocity estimation)
3. Control law evaluation
4. PWM output update
5. Execution time measurement (profiling)

This structure guarantees **deterministic timing** and synchronized execution of sensing, control, and actuation.

---

## 🔁 Implemented Control Modes

### Position Control
- Cascade control (position → velocity)
- Proportional control
- Bang–bang (on–off) control
- Optional **shortest-path angular criterion** to avoid unnecessary rotations

### Velocity Control
- Proportional–Integral (PI) control
- Open-loop control based on experimental PWM–speed mapping
- Bang–bang (on–off) control

All controllers are implemented in **discrete time** and executed inside the periodic control interrupt.

---

## 📏 Measurement and Signal Processing

### Velocity Measurement
- Incremental encoder with **effective resolution enhancement**
- Use of **Configurable Logic Cells (CLC)** to increase pulse count
- Direction detection via quadrature decoding
- Velocity computed per sampling period

### Position Measurement
- Analog potentiometer read via 10-bit ADC
- Digital filtering to mitigate mechanical dead zones
- Angular normalization and wrapping handling

---

## ⚡ PWM Generation

- PWM frequency: **19.6 kHz** (Timer TMR2)
- Dual PWM channels for bidirectional rotation:
  - PWM3 → CCW
  - PWM4 → CW
- Mutual exclusion to prevent driver conflicts
- Start-up dead-zone compensation for reliable motor actuation

---

## 💬 User Interaction

The system can be configured at runtime via **serial commands**:

- Select control mode (position / velocity)
- Choose reference source (potentiometer / numeric input)
- Modify controller gains
- Enable/disable shortest-path logic
- Query internal variables and timing information
- Stream data for external visualization (e.g., MATLAB)

Local feedback is provided through:
- LCD display
- Status LEDs

<p align="center">
  <img src="Imagenes/modo-pos.jpg" alt="Prueba de LEDs" width="300">
</p>

---

## 📊 Experimental Validation

The implementation was experimentally validated on the MF2024 unit, demonstrating:
- Stable control behavior across all modes
- Deterministic execution within the sampling period
- Acceptable steady-state errors
- Clear trade-offs between control performance and computational cost

Execution-time profiling confirms that even the most demanding control configurations remain well below the sampling deadline.

<p align="center">
  <img src="Imagenes/resp-pos.jpg" alt="Validacion de la planta" width="600">
</p>

---

## 📚 References

- L. A. Orbegoso Moreno, *Development of a Position and Speed Control System for a DC Motor using a PIC16F1718*, University of Oviedo, 2025. :contentReference[oaicite:0]{index=0}
- K. Ogata, *Modern Control Engineering*, 5th ed.
- N. S. Nise, *Control Systems Engineering*, 7th ed.
- Microchip Technology Inc., *PIC16F1718 Data Sheet*

---

## 🚀 Future Work

Possible extensions include:
- Advanced control strategies (state feedback, observers)
- Higher-resolution sensing devices
- Optimization for higher dynamic performance
- Integration with more complex robotic systems

---

## 🧑‍💻 Author

**Luis Antonio Orbegoso Moreno**  
University of Oviedo  
