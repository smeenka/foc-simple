# Release notes

## Version 0.1.0 dd 2025-09-06

* Initial commit

## Version 0.1.1 dd 2025-09-09

* No functional changes
* Updated some comments in code, and command help menu
* Updated README.md
* Made a comment in code  that part of the code in foc_pwm is copied from library foc v0.3.0

## Version 0.1.2 dd 2025-09-12

* Calibration can be done at any time with about same result
* Torque used for calibration is default 0.25, but can be set before calibration with the tt command
* bugfix for calibration routine
* Added example how to measure the pwm output of an angle sensor

## Version 0.2.0 dd 2026-12-06

* Removed support for Embassy, and focus on RTIC 2.0
* Focus on speed: 
    * mode control loop default on 5 Khz
    * pwm generation on 25 khz
* Focus on code size: binary test-shell is about 27 Kb
* Removed text based command line interface, and replaced by binary interface, based on cdbus protocol
* Interfaces are changed a bit: removed trait SensorCurrent and FocSerial, changed PwmDriver.
* Support for different current modes

## Version 0.2.1 dd 2026-12-08

* No functional changes
* fixed small bug (velocity limit read value)
* Code cleaning
* Renamed al EFocCommand to FocCommand and all EFocEvent to FocEvent.
* Added more documentation to the code

## Version 0.3.0 dd 2026-12-24

* User can select out of 2 apis: binary cdnet or textual simple-foc api
* Adapted the tests to support the 2 possible api's
* Default api (no feature switch): is the simple foc api
* User can select for 1 (default), 2,3 or 4 motors with feature switch

