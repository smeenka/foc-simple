pub mod foc_100hz_controller;

cfg_select! {
  feature = "api_cdnet" => {
    pub mod foc_command_binary;
  }
  _ => {
    // default gui interface is the simple foc web controller
    pub mod foc_command_textual;
  }
}

pub mod foc_hall_sensor;
pub mod foc_pwm;
pub mod foc_simple;

use fixed::types::I16F16;
pub use foc_hall_sensor::FocHallSensor;

use crate::{EFocSimpleError, Result};

#[derive(Clone, Debug, PartialEq)]
pub enum EModulation {
  /// Generate PWM values based on a sinusoidal waveform.
  ///
  /// While this method is very simple (and fast) it is less efficient than SpaceVector
  /// as it does not utilise the bus voltage as well.
  Sinusoidal,
  /// Generate PWM values based on a trapezoidal wave.
  ///
  /// Note that for this method to work properly, when the output is 0 the
  /// resective channel should be disabled/set as high impedance.
  Trapezoidal,
  /// Generate PWM values based on a square wave.
  //Square, not yet working, causes the motor to behave bad
  SpaceVector,
}

pub trait PwmDriver {
  /// set the pwm duty cycles for A B and C. on index 0,1,2
  fn set_pwm(&mut self, duty_cycles: [u16; 3]) -> Result<()>;
  // enable or disable the pwm output stage. If disabled the outputs are of high impedance, sor the motor can freerun
  fn set_enabled(&mut self, enabled: bool);
}

#[derive(Clone, Debug, PartialEq)]
pub enum EDir {
  Stopped,
  Cw,
  Ccw,
}

#[derive(Clone, Debug, PartialEq)]
pub struct CalParams {
  dir: EDir,
  zero: I16F16,
}
impl CalParams {
  pub fn new(dir: EDir, zero: I16F16) -> Self {
    CalParams { dir, zero }
  }
}

#[derive(Clone, Debug, PartialEq)]
pub enum EFocMode {
  Idle,
  Calibration(Option<CalParams>),
  Velocity(bool),
  Angle(bool),
  Torque,
  Error(EFocSimpleError),
}
#[derive(Clone, Debug, PartialEq)]
#[repr(u8)]
pub enum ECurrentMode {
  None = 0,
  BackEmfModel = 1,
  CurrentMeasure = 2,
}
