# foc-simple

Library for controlling blcd motors with Field Oriented Control (foc).
With this library one can control blcd motors with RTIC 2.x.

## Goals

* Exclusively use fixed-point math for all FOC calculations, using the fixed crate.
* Generic over angle sensors, current sensors, and PWM drivers.
* No heap allocations anywhere.
* Should be used with RTIC 2.0,
* Multiple motors can be controlled. Current implementation is for one motor.
* Able to do the startup calibration of the motor
* reuse library foc v0.3.0 as much as possible
* Almost all parameters should be accessable via the API
* focus on speed and code size (less than 32k)

The library does provide interfaces for:
* angle sensor
* pwm driver

The user of this library should implement these interfaces. The user will have to solve all the nitty gritty details for controlling the hardware.

In this way the library can stay very generic. 

This library provides:
* do a calibration (10)
* run the motor in angle mode (2). Set the requested position in radians
* run the motor in torque mode (3). Set the torque with a value from 0..1. A maximum speed can be set
* run the motor in open (4)  or closed (1) loop velocity mode. Set the speed in revolutions/sec. An acceleration can be set in revolutions/sec2
* Motor power output stage can be enabled/disabled.
* provide graphs, at 100 /sec, for speed, angle, revolutions, voltage_q and voltage_d
* 3 current modes:
    * None: no compensatioo for back emf
    * BackEmf compensation: compensate for the backemf, by decreasing the voltage_d, with a factor, multiplied with the speed. In this way the speed and torque of the motor at high speed is increased
    . Be carefull with setting this parameter. A too high value can cause violent behaviour of the motor.
    * Measured current mode: voltage_d is via a pid controlled by the measured current values for 2 windings. This mode is present, but not tested yet.
* a binary api based on **[CD-BUS](https://github.com/dukelec/cdnet/wiki/CDNET-Intro-and-Demo)** protocol
* A register description file for the **[cdbus-gui](https://github.com/dukelec/cdbus_gui)**  in examples/snr8503-foc/cdbus_gui.

The working of the currentmodes can nicely be observed with the graph which shows the voltage_q and voltage_d in real time.

# Examples

This library provides example binaries for the platforms:
* nucleo-f103fb + x-nucleo-IHMO7m1 hat
* Storm32 v1.31
* Snr8503 1.8 KW blc motor board 

For more info see the **[README.md](https://github.com/smeenka/foc-simple/tree/main/examples#readme)** inside the examples directory in the github repository.


# Calibration

Calibration should be done before each startup of the application.
Calibration parameters (direction and electrical offset) can be discovered automatically. or set in the application, if known.

|Register | value | description 
| --- | --- | --- 
|0x100|1|Enable output stage
|0x101| 10|mode to calibration
|0x14C| xxx| Read the discovered electric angle

The discovered values can be also beobserved in the RTT channel.

The electrical angle can also be set via register 0x14C.
Be careful with this setting. If set incorrectly it can damage the motor.

# Number of poles

To figure out the number of poles of a motor execute next steps:

|Register | value | description 
| --- | --- | --- 
|0x100|1|Enable output stage
|0x101|0|Mode to Idle
|0x150|1|Number of poles to 1 (mode must be Idle)
|0x101| 10|mode to calibration
|0x101| 1| mode to velocity, closed loop
|0x104| 1| Set target speed to 1 revolution /sec

If the motor takes 7 seconds to do 1 revolution, the number of poles is 7. Repeat the above steps and set the number of poles to 7. 1 revolution should take now exact 1 second.

Same procedure also works with open loop velocity mode (4). Disadvantage is that the motor does draw a lot of current with the default settings (pid_vel limit = 0.5)
Decrease this limit to 0.1 for the open loop mode.

The registers can be easily set with the cdbus-gui.


## Buiding this library

To build this library:
* cargo build --release
