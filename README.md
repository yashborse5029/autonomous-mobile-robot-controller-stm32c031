\# Real-Time Autonomous Mobile Robot Controller



\### STM32 | Embedded C | FreeRTOS | Real-Time Control | Robotics



A modular embedded control system developed during my Autonomous Mobile Robot Control internship at \*\*ElevanceSkills Technology Private Limited\*\*.



The project focuses on reliable sensor acquisition, quadrature encoder processing, deterministic stepper motor control, real-time task scheduling, autonomous navigation and fault-aware safety supervision.



\## Project Overview



Autonomous mobile robots must make decisions using sensor information that may be noisy, delayed or unreliable. They must also coordinate multiple control activities while responding safely to faults.



This project implements a real-time controller using the STM32C031C6Tx microcontroller and Embedded C.



The architecture uses modular software components, interrupt-driven peripheral handling, FreeRTOS integration, host-side testing and Wokwi simulation.



\## Key Features



\- Non-blocking ultrasonic distance measurement.

\- Sensor fault detection and stale-data rejection.

\- Quadrature encoder decoding and wheel feedback.

\- Independent stepper motor control.

\- Timed STEP/DIR pulse generation.

\- Command expiry and stale-command rejection.

\- FreeRTOS task coordination using CMSIS-RTOS2.

\- Navigation state machine and safety supervision.

\- Latched fault handling and controlled recovery.

\- Host-side regression testing and fault injection.

\- STM32 firmware build and memory verification.



\## System Architecture



The project is divided into six major development tasks.



| Task | Module | Description |

|---|---|---|

| Task 1 | Echo Sentinel | Ultrasonic sensing and sensor fault detection |

| Task 2 | Quadrature Witness | Encoder decoding and wheel feedback |

| Task 3 | Step Engine | Deterministic dual-channel motor control |

| Task 4 | Bus and Backbone | FreeRTOS integration and task scheduling |

| Task 5 | Navigator and Guardian | Navigation and safety supervision |

| Task 6 | Proof Bench | Testing, verification and resource analysis |



\## Hardware and Development Environment



\### Target Hardware



\- Microcontroller: STM32C031C6Tx

\- Development board: Nucleo-C031C6

\- Ultrasonic sensor: HC-SR04

\- Motor control: STEP/DIR interface

\- Encoder interface: Quadrature signals



\### Software and Tools



\- Embedded C

\- STM32CubeMX

\- STM32CubeCLT

\- FreeRTOS

\- CMSIS-RTOS2

\- CMake

\- Ninja

\- Visual Studio Code

\- Wokwi Simulator

\- GCC ARM Embedded Toolchain



\## Project Structure



```text

Autonomous\_Mobile\_Robot/

│

├── Core/

├── Drivers/

├── app/

├── echo/

│   ├── inc/

│   ├── src/

│   └── port/

│

├── quad/

│   ├── inc/

│   ├── src/

│   └── port/

│

├── step/

│   ├── inc/

│   ├── src/

│   └── port/

│

├── rtos/

├── nav/

├── tests/

├── wokwi/

├── evidence/

│

├── TASK\_1/

├── TASK\_2/

├── TASK\_3/

├── TASK\_4/

├── TASK\_5/

├── TASK\_6/

│

├── CMakeLists.txt

└── README.md

```



\## Testing and Verification



The project uses multiple verification approaches:



\*\*1. Host-side testing\*\*

\- Functional testing of portable modules.

\- Boundary-condition testing.

\- Regression testing.

\- Fault-handling verification.



\*\*2. STM32 firmware verification\*\*

\- CMake configuration and compilation.

\- ARM GCC linking.

\- Flash and RAM usage analysis.



\*\*3. Wokwi simulation\*\*

\- Sensor signal observation.

\- Motor-control waveform verification.

\- Fault injection.

\- Serial output monitoring.



\### Latest Verified Results



| Verification | Result |

|---|---|

| Host test suite | 54 tests passed |

| STM32 firmware compilation | Successful |

| STM32 firmware linking | Successful |

| Flash usage | 29,512 bytes (90.06%) |

| RAM usage | 8,936 bytes (72.72%) |



Target memory configuration: 32 KB Flash and 12 KB RAM.



\## Build Instructions



Install the STM32CubeCLT toolchain, CMake and Ninja.



Open the project directory in a terminal:



```powershell

cd Autonomous\_Mobile\_Robot

```



Configure the Debug build:



```powershell

cmake --preset Debug

```



Compile the firmware:



```powershell

cmake --build --preset Debug

```



Run the host test suite:



```powershell

.\\build\_host\\tests.exe

```



\## Evidence and Documentation



The repository includes separate folders for all six internship tasks.



\- `TASK\_1/` – Ultrasonic sensor driver evidence.

\- `TASK\_2/` – Quadrature encoder evidence.

\- `TASK\_3/` – Stepper motor control evidence.

\- `TASK\_4/` – RTOS integration evidence.

\- `TASK\_5/` – Navigation and safety evidence.

\- `TASK\_6/` – Testing and verification evidence.

\- `evidence/` – Additional logs, waveforms and verification files.



\## Internship Information



\*\*Organization:\*\* ElevanceSkills Technology Private Limited  

\*\*Role:\*\* Autonomous Mobile Robot Control Intern  

\*\*Department:\*\* Electronics \& Telecommunication Engineering  

\*\*Institution:\*\* Sinhgad Institute of Technology and Science, Pune  

\*\*Academic Year:\*\* 2026–2027  

\*\*Project Type:\*\* Embedded Systems, Real-Time Control and Robotics



\## Future Improvements



\- Physical robot integration and hardware validation.

\- Real-world motor and encoder testing.

\- Extended timing and CPU-utilisation measurements.

\- Navigation performance testing under real operating conditions.

\- Further optimisation of Flash and RAM usage.



\## Author



\*\*Yash Hemant Borse\*\*



Electronics \& Telecommunication Engineering  

Sinhgad Institute of Technology and Science, Pune



GitHub: \[yashborse5029](https://github.com/yashborse5029)



\---



\*Developed as part of the Autonomous Mobile Robot Control Internship at ElevanceSkills Technology Private Limited.\*

