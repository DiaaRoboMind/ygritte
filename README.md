# Ygritte 1.0

A 3D-printed robot arm that moves in sync with its digital twin in MATLAB.

```matlab
arm = EezyArm("/dev/ttyACM0");
arm.go(20, 30, -15)      % the real arm and the 3D model move together
```

<!-- Videos: open this file on github.com, click the pencil, and drag each video onto the line below its title. -->

**The real arm**

https://github.com/user-attachments/assets/6bd5ece6-79ee-4033-a70d-60bf82349e6e

https://github.com/user-attachments/assets/1786dfb7-ddf2-4a6d-b4db-67ddd030a6a6

**The simulation**

https://github.com/user-attachments/assets/ddf1adbd-ff28-42f9-9e86-9f0d069913da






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


| Servo | PCA9685 channel |
|---|---|
| Base | 15 |
| Lower arm | 12 |
| Upper arm | 4 |
| Gripper | 3 |




## Credits

- Mechanical design: [EEZYbotARM](https://www.thingiverse.com/thing:1015238) by daGHIZmo. The STL files are not included here; see that page for their licence.

