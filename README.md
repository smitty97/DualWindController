# DualWindController

Arduino-based dual fan wind controller for simulators. It drives a left and a right fan independently from simulator data sent over USB serial by Departed Reality Sim Manager (DRSM), or runs both together from a knob.

![Two ducted SEAFLO fans mounted on either side of the wheel on a sim rig](wind1.png)

## Parts

| Qty | Part | Notes |
| --- | --- | --- |
| 1 | [Pololu A-Star 32U4 Prime SV](https://www.pololu.com/product/3114) | Arduino Leonardo-compatible board |
| 1 | [Pololu Dual MC33926 Motor Driver Shield](https://www.pololu.com/product/2503) | 5–28 V, 3 A continuous per motor |
| 2 | DC fans | I use 24 V 4" SEAFLO fans, 3 A max |
| 1 | Motor power supply | Matched to the fans; I use 24 V |
| 1 | SPDT ON-OFF-ON switch | Selects the mode |
| 1 | 10k potentiometer | Sets the fan speed or minimum wind |

12 V fans should also work with a 12 V supply, but I haven't tested them.

## Controls

![Control panel with a speed knob and a SIM - MANUAL toggle switch](wind2.png)

### Mode switch

| Position | Mode | What the fans do |
| --- | --- | --- |
| Pin 3 connected to GND | **Manual** | Both fans run at the speed set by the knob |
| Center | **Off** | Both fans stop |
| Pin 2 connected to GND | **Simulator** | Each fan follows its own speed from the simulator |

### Potentiometer

The knob does a different job in each mode:

- **Manual:** sets the speed of both fans, from off to full speed.
- **Simulator:** sets the *minimum* wind. The fans never drop below the knob setting, and the simulator raises them above it, up to full speed. Turn the knob all the way down to let the simulator control the full range, including off.
- **Off:** has no effect.

If simulator data stops arriving in Simulator mode, both fans go to the knob setting after several seconds. They don't shut off unless the knob is all the way down, so use the center switch position to stop them.

## Wiring

**Switch**

| Switch terminal | Arduino pin |
| --- | --- |
| Center (common) | GND |
| Outer terminal 1 | 2 (simulator) |
| Outer terminal 2 | 3 (manual) |

No resistors are needed; the sketch uses the internal pull-ups.

**Potentiometer**

| Pot terminal | Arduino pin |
| --- | --- |
| Wiper (middle) | A2 |
| Outer terminal 1 | GND |
| Outer terminal 2 | 5V |

If the knob works backwards, swap the two outer wires.

**Fans and power**

- Left fan to the shield's M1 output, right fan to M2.
- Motor supply to the shield's power input.

The shield itself uses pins 4, 7, 8, 9, 10, 12, A0 and A1, so leave those free.

> **Caution:** the shield has an optional jumper that powers the Arduino from the motor supply. The A-Star SV accepts 5–36 V, but many other Arduino boards can't take 24 V. Check your board before fitting the jumper.

## Installing the sketch

1. In the Arduino IDE, open the Library Manager and install **DualMC33926MotorShield**.
2. Open `DualMC3392FanDRSM.ino`.
3. Select your board and port, then upload. The A-Star can be programmed as an Arduino Leonardo.

## Simulator setup

In DRSM, on the **Sim Config** tab, add a **Wind** entry. Set the type to **Dual** and the PWM limits to 0% and 100%.

![DRSM Sim Config tab with a Wind entry set to Dual, PWM limits 0% to 100%](drsm1.png)

On the **Output** tab, add a serial output with these settings:

- **COM Port:** your controller's port (mine is COM10)
- **Baudrate:** 115200, with no parity, 8 data bits and 1 stop bit
- **Output Type:** Binary
- **Output Rate:** 20 ms
- **Axis Qty.:** 2
- **Position Bits:** 8
- **Port 1:** Wind, Wind Left
- **Port 2:** Wind, Wind Right

Leave the startup, shutdown, prefix and suffix fields empty.

![DRSM Output tab with the serial settings and left and right wind port mapping](drsm2.png)

On the **Profile Editor** tab, select your game's profile, click **+** to add the **Wind Simulator** cue, and make sure it's enabled. Then set it up:

- **Speed:** sets how strongly your speed drives the wind. **Input Value at Max Output** shows the speed at which the wind reaches maximum (62.5 m/s in my profile).
- **Yaw Rate:** adds more wind on the side turning into the wind. Tick **Enable** to use it, and set the amount with the slider.

![DRSM Profile Editor tab with the Wind Simulator cue, showing the Speed and Yaw Rate sliders](drsm3.png)

### Serial format

With these output settings, each update is two raw bytes:

| Byte | Fan | Range |
| --- | --- | --- |
| 1 | Left (M1) | `0x00` (minimum set by the knob) to `0xFF` (full speed) |
| 2 | Right (M2) | `0x00` (minimum set by the knob) to `0xFF` (full speed) |

## Adjusting for your fans

`MOTORTHRESHOLD` (default `50`, on a 0–400 scale) is the speed at which the fans start to turn. Anything at or below it is treated as off. Raise it if your fans hum without spinning at low settings.
