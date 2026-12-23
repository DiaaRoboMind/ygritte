# Ygritte 1.0

A 3D-printed robot arm that moves in sync with its digital twin in MATLAB.

```matlab
arm = EezyArm("/dev/ttyACM0");
arm.go(20, 30, -15)      % the real arm and the 3D model move together
```

<!-- Videos: open this file on github.com, click the pencil, and drag each video onto the line below its title. -->

**The real arm**

**The simulation**

![Simulated poses](media/model_poses.png)

## What it does

- Moves the base, lower arm and upper arm by angle, slowly and together
- Shows the same motion live on a 3D model built from the real STL parts
- Refuses any move that would make the arm hit itself or the table
- Has a full Simscape Multibody model, with the three closed-loop parallelograms, built by script

## Hardware

| Part | Notes |
|---|---|
| EEZYbotARM MK1, 3D printed | mechanical design by daGHIZmo |
| 4 x SG90 servo | base, lower arm, upper arm, gripper |
| Arduino Uno | |
| PCA9685 servo driver | I2C address 0x40 |
| 5 A buck converter | set to 5.0 V **before** connecting anything |
| 2 x 18650 cells in series | 7.4 V nominal |

### Wiring

| From | To |
|---|---|
| Battery + / - | converter IN+ / IN- |
| Converter OUT+ / OUT- | PCA9685 green terminal V+ / GND |
| Arduino 5V, GND, A4, A5 | PCA9685 VCC, GND, SDA, SCL |

| Servo | PCA9685 channel |
|---|---|
| Base | 15 |
| Lower arm | 12 |
| Upper arm | 4 |
| Gripper | 3 |

Lithium cells can start a fire if they are shorted. Insulate every joint, and take the cells out when you stop.

## Run it

1. Install the *Adafruit PWM Servo Driver* library and upload `firmware/ARM_deg/ARM_deg.ino`.
2. Download the [EEZYbotARM STL files](https://www.thingiverse.com/thing:1015238) into `matlab/stl`.
3. Close the Arduino Serial Monitor. In MATLAB, go to the `matlab` folder:

```matlab
arm = EezyArm("");               % 3D model only, no hardware
arm = EezyArm("/dev/ttyACM0");   % real arm + model
eezy_demo(arm)                   % show routine, about 40 s
arm.off                          % hold the arm first: the motors release
```

For the Simscape Multibody model, run `build_arm` and press Run in Simulink.
It was made in MATLAB R2026b, where Mechanics Explorer needs a separate Java install.

### Angles

| Angle | Zero | Positive | Range |
|---|---|---|---|
| base | straight ahead | left | -45 to 45 |
| lower arm | vertical | forward | -10 to 55 |
| upper arm | level | up | -70 to 34 |

Some combinations inside these ranges are refused too, because the two arms would touch.

**Check your own servos first.** The zero positions in `ARM_deg.ino` (`ZERO_B`, `ZERO_S`, `ZERO_E`) fit this arm only. On another arm, wrong values can push the servos against the frame.

## Known limits

- SG90 servos send no position back, so the software assumes the arm starts in the home pose.
- The gripper works, but its open and closed positions are not calibrated yet.
- The fingers are fixed in the simulation.

## Roadmap

- **1.1** pick and place
- **1.2** inverse kinematics: go to any point
- **2.0** camera (ESP32-CAM) and colour sorting
- **3.0** object recognition

## Credits

- Mechanical design: [EEZYbotARM](https://www.thingiverse.com/thing:1015238) by daGHIZmo. The STL files are not included here; see that page for their licence.
- Code written with help from Claude, an AI assistant by Anthropic.
- Built for a Robot Kinematics and Dynamics course at Jordan University of Science and Technology.

The code in this repository is under the MIT licence.
