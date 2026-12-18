## bunty

ultrasonic obstacle avoiding car built on a premade 4(using only 2 of them)WD chassis.

uses a non-blocking `millis()` state machine (`bunty.ino`) with a servo-mounted ultrasonic sensor to slow down smoothly, scan left and right, and steer around obstacles without stalling the main loop.

## components

- **Arduino Uno** (ATmega328P, 16 MHz): main microcontroller
- **L298N**: dual H-bridge motor driver (up to 2A per channel, onboard 5V regulator)
- **2× Geared DC Motors**: differential drive with wheels
- **HC-SR04**: ultrasonic distance sensor (mounted on scan servo)
- **SG90**: micro servo motor (pan mount for HC-SR04: `20°` right / `90°` front / `160°` left)
- **Premade Chassis**: 4(using only 2)WD car chassis kit (frame, makeshift caster plate, servo mount, battery holder)
- External battery pack (7.4V), jumper wires, and mounting hardware

## process

built on a premade 2WD chassis so the focus stayed on wiring and reliable obstacle-avoidance logic rather than fabricating a frame from scratch.

the first pass (`v1`) used blocking `pulseIn()` and `delay()` calls, which stalled the loop for tens of milliseconds at a time. `bunty.ino` rewrites the whole car as a non-blocking `millis()`/`micros()` state machine (`DRIVE`, `BACKUP`, `SCAN_LEFT`, `SCAN_RIGHT`, `TURN`) with a 5-sample median filter, temperature-compensated speed of sound (`25.0 °C`), proportional approach slowdown (`50 cm` down to `25 cm`), and corner-escape logic.

## how it looks
<div align="center">

![demo run](assets/demoRun.gif)

*before it actually worked (low turning time(ms))*

</div>

## schema

#### wiring

![fritzing schema](assets/schema_bb.png)
*fritzing schema*


#### 1. power architecture

```
[Battery Pack: 7.4V]
 (+) ──────────────────────────────────────┐                   (-)
  │                                        │                    │
  ▼                                        ▼                    ▼
L298N +12V (Motor Power)               Uno VIN           Common GND Rail
  │  (5V-EN Jumper ON)              (Onboard LDO)              │
  ▼                                        │                    ├──> Uno GND
L298N +5V (Regulated Out)                  ▼                    ├──> L298N GND
  │                                    Uno 5V Pin               ├──> HC-SR04 GND
  └──> SG90 VCC (Servo Power)              │                    └──> SG90 GND
                                           └──> HC-SR04 VCC
```

#### 2. interactive system circuit diagram

```mermaid
flowchart TD
    subgraph Power["Battery Pack (7.4V)"]
        VBAT["+V Rail (Red)"]
        GND["Common GND Rail (Black)"]
    end

    subgraph UnoMCU["Arduino Uno"]
        VIN["VIN (7.4V-12V In)"]
        U5V["5V Pin (5V Out)"]
        UGND["GND"]
    end

    subgraph Driver["L298N Motor Driver"]
        V12["+12V (Motor Power)"]
        V5L["+5V (Regulated Out, Jumper ON)"]
        LGND["GND"]
        OUTA["OUT1, OUT2"]
        OUTB["OUT3, OUT4"]
    end

    subgraph SensorMount["Scan Head"]
        US["HC-SR04 Ultrasonic"]
        SERVO["SG90 Servo"]
    end

    subgraph Motors["Actuators"]
        ML["Left Geared DC Motor"]
        MR["Right Geared DC Motor"]
    end

    %% Power Distribution
    VBAT --> V12
    VBAT --> VIN
    VIN -.-> U5V
    U5V --> US
    V5L --> SERVO

    %% Common Ground
    GND --> UGND
    GND --> LGND
    GND --> US
    GND --> SERVO

    %% Motor Outputs
    OUTA --> ML
    OUTB --> MR

    %% Uno to L298N Controls
    UnoMCU -- "D5 (ENA), D7 (IN1), D8 (IN2)" --> Driver
    UnoMCU -- "D6 (ENB), D12 (IN3), D13 (IN4)" --> Driver

    %% Uno to Ultrasonic & Servo
    UnoMCU -- "D9 (TRIG)" --> US
    US -- "D10 (ECHO)" --> UnoMCU
    UnoMCU -- "D11 (PWM Signal)" --> SERVO
```

#### complete pinout table

| Source Device & Pin | Destination Device & Pin | Voltage Level | Function / Description |
| :--- | :--- | :--- | :--- |
| **Battery (+)** | **L298N `+12V` (VMS)** | **7.4V–12V** | Raw battery power for driving DC motors |
| **Battery (+)** | **Uno `VIN`** | **7.4V–12V** | Raw battery input to Uno onboard 5V regulator |
| **Battery (-)** | **Common GND Rail** | **0V** | Shared ground reference for all components |
| **L298N `+5V` (5V-EN ON)** | **SG90 `VCC` (Red)** | **5.0V** | Servo power (isolated from Uno 5V regulator) |
| **Uno `5V` (Output)** | **HC-SR04 `VCC`** | **5.0V** | Power for ultrasonic sensor |
| **Uno `GND`** | **Common GND Rail** | **0V** | Microcontroller reference ground |
| **L298N `GND`** | **Common GND Rail** | **0V** | Motor driver reference ground |
| **HC-SR04 `GND`** | **Common GND Rail** | **0V** | Ultrasonic sensor ground |
| **SG90 `GND` (Brown/Black)** | **Common GND Rail** | **0V** | Servo ground |
| **Uno `D5`** | **L298N `ENA`** | 5V PWM | Left motor speed control (Timer0) |
| **Uno `D7`** | **L298N `IN1`** | 5V Logic | Left motor direction A |
| **Uno `D8`** | **L298N `IN2`** | 5V Logic | Left motor direction B |
| **Uno `D6`** | **L298N `ENB`** | 5V PWM | Right motor speed control (Timer0) |
| **Uno `D12`** | **L298N `IN3`** | 5V Logic | Right motor direction A |
| **Uno `D13`** | **L298N `IN4`** | 5V Logic | Right motor direction B |
| **Uno `D9`** | **HC-SR04 `TRIG`** | 5V Logic | Ultrasonic trigger pulse (10 µs) |
| **HC-SR04 `ECHO`** | **Uno `D10`** | 5V Logic | Ultrasonic echo pulse return |
| **Uno `D11`** | **SG90 `Signal` (Orange/Yellow)** | 5V PWM | Servo angle control (`20°` / `90°` / `160°`) |
| **L298N `OUT1, OUT2`** | **Left Geared DC Motor** | $\pm V_{\text{bat}}$ | Left drive wheel output |
| **L298N `OUT3, OUT4`** | **Right Geared DC Motor** | $\pm V_{\text{bat}}$ | Right drive wheel output |

## mistakes i made

- using blocking `pulseIn()` and `delay()` in v1, which froze the loop and made obstacle reactions laggy
- not trimming left vs right motor speeds early on : cheap geared DC motors rarely match (`LEFT_TRIM = 55`, `RIGHT_TRIM = 99` in `bunty.ino`)
- reading the HC-SR04 right after commanding the servo to swing, picking up stale readings mid-sweep (fixed with `SERVO_SETTLE_MS = 450` and `sensor.flush()`)
- forgetting that `TURN_90_MS` (`1000` ms) changes a lot across tile, wood, and carpet
- getting stuck oscillating in corners before adding repeat-avoid detection (`lastAvoid < 2500` ms adds extra turn time) and dead-end U-turns
- missing a shared ground between the battery/L298N and Arduino Uno during initial breadboard tests
- not designing the chassis properly, had to use a makeshift sliding caster and taking out the front wheels
