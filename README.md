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
* serial tx sender
* pwm driver

The user of this library should implement these interfaces. The user will have to solve all the nitty gritty details for controlling the hardware.

In this way the library can stay very generic. 

One can select from 2 different api's:

|Option 1 |  binary api with feature flag api_cdnet enabled|  
| --- | --- |
|api:| cdnet|
|code size|very small (test-shell ca 27k)|
|api description|**[CD-BUS](https://github.com/dukelec/cdnet/wiki/CDNET-Intro-and-Demo)**|
|gui|**[cdbus-gui](https://github.com/dukelec/cdbus_gui)** |

| Option 2 |  textual api (default, no feature flag)|  
| --- | --- |
|api:| simple-foc api machine readable|
|code size|big (test-shell ca 60k)|
|api description|**[simple-foc api](https://docs.simplefoc.com/commander_motor)**|
|gui|All guis supported by **[simple-foc](https://simplefoc.com/)** project
| |For example **[Web Gui](https://webcontroller.simplefoc.com)**. |
| Note | api can be used directly in serial terminal |
|      | 1E1  1FR  1C1 15  (enable, init, velocity mode, 5 revolutions/sec)  


Selectable modes:

|mode|limit|unit| remark|
|---|---|---|---|
|angle|unlimited|radians|shaft position is set, 63 rad is ca 10 revolutions|
|velocity |limited by motor|revolutions / sec| acceleration can be set in rev/s2|
|velocity open loop | limited by motor | revolutions / sec| motor will much more current|
|torque| -1..1 | --- | Max speed can be set separare (1LV command)|

The ouput stage can be enabled/disabled.

Current modes:
|mode|limit|unit| remark|
|---|---|---|---|
|None| no compensation for back emf|
|BackEmf compensation| compensate for the backemf, by decreasing the voltage_d, with a factor, multiplied with the speed. In this way the speed and torque of the motor at high speed is increased
| Measured current mode| voltage_d is via a pid controlled by the measured current values for 2 windings. This mode is present, but not tested yet|

The working of the currentmodes can nicely be observed with the graph which shows the voltage_q and voltage_d in real time.

# Examples

This library provides example binaries for the platforms:
* nucleo-f103fb + x-nucleo-IHMO7m1 hat (only textual api)
* Storm32 v1.31 ((binary and textual api))
* Snr8503 1.6 KW blc motor board  (only binary api)

For more info see the **[README.md](https://github.com/smeenka/foc-simple/tree/main/examples#readme)** inside the examples directory in the github repository.


# Calibration

Calibration should be done before each startup of the application.
Calibration parameters (direction and electrical offset) can be discovered automatically. or set in the application, if known.

# Number of poles

To figure out the number of poles:
* Set the number of poles to 1
* Open loop velocity to 1 revolution per second
* If the motor takes 7 seconds to do 1 revolution, the number of poles is 7. Repeat the above steps and set the number of poles to 7. 1 revolution should take now exact 1 second.


## Buiding this library

To build this library for the textual api:
* cargo build --release
