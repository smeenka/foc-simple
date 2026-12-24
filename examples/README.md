# foc_simple_test

Tests are done with 3 boards
* storm32 v1.31    gimbal board for 3 small gimbal motors
* nucleo-f103rb + x-nucleo-IHMO7m1 hat
* snr8503 - cheap chinese blcd driver board 20 Amp 80 volt.

# Storm32 

Connected to this board is one 2804H small Gimbal motor. For feedback an as5600 magnetic encoder board is mounted on the back of the motor. 
For this test only one motor is tested. For 2 motors the current setup is not suited, highspeed access over 2 i2c ports is not stable is my assumption.

Note that with this library it is perfectly possible to control 2 or more motors.

The serial port should be connected to the RC connector near MOTO.

## Build and run

Copy the memory.x file from the folder examples/storm32 to the parent folder (examples)

To build an run an example in the src/bin folder one has to:
* connect the board with an stlink probe
* step into one the example dirs examples/f103-cb
* cargo run --release --bin your-selected-binary



## Nucleo nucleo-f103rb

Connected to this board is a heavy 24 volt BLCD motor with planetary gear box, and digital HALL sensors as feedback.

This board and the Hat need some modification to get it working.

On the nucleo board:
* Remove SB15 zero ohm resistor. This will disconnect  the SWO signal of the CN4 connector to PB3. PB3 is connected to one of the hall sensors

On the x-nucleo-IHMO7m1 Hat:
* Remove R82. This will break the connection between the current feedback 2 and PB13. PB13 can now be freely used
* Remove R49. This will break the connection between the chip enable and PB14. PB14 can be now freely used.
* Connect a jumper wire from PB3 (hall sensor 2) to PB14.

Now all hall sensors can be handled by one interrupt (EXTI15_10). This is important in RTIC, as now the hall sensor can be a local dependency, and no locking is needed to access it.

The push button on the nucleo board can be used now (connected to PC13), if needed. In RTIC it will generate the EXTI15_10 interupt.

## Build and run

Copy the memory.x file from the folder examples/f103-cb to the parent folder (examples)

To build an run an example in the src/bin folder one has to:
* connect the board with an stlink probe
* step into one the example dirs examples/f103-cb
* cargo run --release --bin your-selected-binary

## foc_impl

The module foc_impl in the application directory provides all implementations for the traits, as needed for the library. 

This can be used as example and starting point how to implement these interfaces.

# SNR8503 blcd power board

The snr8503 is a Chinese BLCD board with remarkable capabilities (20 Amperes at 80 volt) and good quality, and very cheap.

The control chip on the board is a dedicated chinese chip. A first version of the HAL for this chip is available, but yet very incomplete. Some peripherals inside the chip are dedicated for the job (hal input and bldc motor timer) and very usefull.

Flashing the chip can be done very well with the pico-probe. 
More information agout how to flash the board, see the **[README.MD](https://github.com/smeenka/snr8503x-hal/blob/main/examples/README.md)** in github  repository 

## Build and run

Copy the memory.x file from the folder examples/snr8503-foc to the parent folder (examples)

To build an run an example in the src/bin folder one has to:
* connect the board with a pico-probe
* step into one the example dirs examples/snr8503-foc
* BINARY=**your_binary** make flash

Note that the feature flag api_net is present in the cargo.toml.
Only the binary api can be flashed to the chip, as the internal flash is not big enough for the textual api.


## Available tests

| binary | description | comment |
|  --- | --- | ---  |
|test-serial|Basic low level test of serial  port.| Only needed to check serial communication|
|test-pwm|Test the FocPwm object | Only the last step in foc flow is tested: the current loop and the PWM generation from the desired torque and flux  |
|test-angle-pwm|Test angle sensor in PWM mode|In folder  rtic-storm32|
|test-velocity|Test FOC in velocity mode with angle sensor feedback| 
test-cdnet-debug|Test the cdnet command line interface, with no FOC configured, and loaded| Does show that the user interface can even run without any active FOC. User interface is fully decoupled from ccontrol layer
|test-shell|Test the foc library with the command line user interface|Full operation of foc motors via the serial command line interface|

# CdNet-gui

The commandline is based on the cdbus interface. More information you find in :https://github.com/dukelec/cdbus_gui. Also about the cdbus standard.

Install the cdbus_gui on you local computer. Copy the register descripton file (found in examples/snr85o3-foc/cdbus_gui) in the cdbus_gui/config directory.

How to use cdbus-gui:
* open the serial port for your device
* Under devices fill in a name and the bus address (00:00:20)
* Select a register description in the dropdown list (cdblcd-v0.1.1.json)
* A new tab is opened, with all the registers
* Enable the output stage (write '1' to register 0x100)
* Do calibration (write '10' to register 0x101)
* Select a mode, eg velocity (write '1' to register 0x101)
* Write target speed to target register (0x104) (in revolutions/sec)

![cdbus images](images/cdbus_devices.png)

# Simple foc textual api

* The textual api can be used directly on the command line:
* 1E1  enable motor
* 1FR  do motor calibration
* 1C1  select closed loop velocity control
* 1LA5 set acceleration to 5 revolutions/sec2
* 15  run the motor with 5 revolutions per second

* Best ui for this api is **[Web Gui](https://webcontroller.simplefoc.com)**
* Note that getting WebSerial running can be tricky onder Linux due to sandboxed Chromium
 
