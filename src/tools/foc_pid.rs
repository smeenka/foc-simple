use fixed::types::I16F16;

#[cfg(feature = "api_cdnet")]
use crate::cdnet::CdnetPacket;

#[cfg(not(feature = "api_cdnet"))]
use crate::EPidParameter;

use crate::tools::shaft_position::ShaftPosition;

/// A fixed-point PID controller.
/// note that the time element is omitted. The delta time is very constant in the foc controller
/// So this pid is only usable for this foc controller.
#[derive(Clone)]

pub struct FocPid {
  kp: I16F16,
  ki: I16F16,
  kd: I16F16,

  integral: I16F16,
  integral_max: I16F16,
  integral_min: I16F16,

  output_max: I16F16,
  output_min: I16F16,

  last_measurement: I16F16,
  last_position: ShaftPosition,
  ready: bool,
}

impl FocPid {
  pub fn default() -> Self {
    FocPid::new(I16F16::ONE / 3, I16F16::ZERO, I16F16::ZERO)
  }
  /// Create a new PID controller with the given gains.
  pub fn new(kp: I16F16, ki: I16F16, kd: I16F16) -> Self {
    Self {
      kp,
      ki,
      integral: I16F16::ZERO,
      kd,
      last_measurement: I16F16::ZERO,
      last_position: ShaftPosition::new(),
      integral_min: I16F16::NEG_ONE,
      integral_max: I16F16::ONE,
      output_max: I16F16::ONE / 2,
      output_min: I16F16::NEG_ONE / 2,
      ready: false,
    }
  }
  cfg_select! {
    feature = "api_cdnet" => {
      pub fn deserialize(&mut self, message: &mut CdnetPacket) {
        self.kp = message.fetch_i16f16();
        self.ki = message.fetch_i16f16();
        self.kd = message.fetch_i16f16();
        self.integral_max = message.fetch_i16f16();
        self.output_max = message.fetch_i16f16();
        self.integral_max = self.integral_max.clamp(I16F16::ZERO, I16F16::MAX);
        self.output_max = self.output_max.clamp(I16F16::ZERO, I16F16::ONE);
        self.output_min = -1 * self.output_max;
        self.integral_min = -1 * self.integral_max;
      }
      pub fn serialize(&self, message: &mut CdnetPacket) {
        CdnetPacket::add_i16f16(message, self.kp);
        CdnetPacket::add_i16f16(message, self.ki);
        CdnetPacket::add_i16f16(message, self.kd);
        CdnetPacket::add_i16f16(message, self.integral_max);
        CdnetPacket::add_i16f16(message, self.output_max);
      }
    }
    _ => {
      // implementation for textual api

      pub fn set_integral_max(&mut self, max: I16F16) {
        self.integral_max = max.clamp(I16F16::ZERO, I16F16::MAX);
        self.integral_min = -1 * self.integral_max;
      }

      pub fn pid_param(&mut self, param: EPidParameter, do_set: bool) -> EPidParameter {
        match param {
          EPidParameter::P(p) => {
            if do_set {
              self.kp = p
            }
            EPidParameter::P(self.kp)
          }
          EPidParameter::I(i) => {
            if do_set {
              self.ki = i
            }
            EPidParameter::I(self.ki)
          }
          EPidParameter::D(d) => {
            if do_set {
              self.kd = d
            }
            EPidParameter::D(self.kd)
          }
          EPidParameter::Limit(d) => {
            if do_set {
              self.output_max = d
            }
            EPidParameter::Limit(self.output_max)
          }
          EPidParameter::Ramp(d) => {
            if do_set {
              self.integral_max = d
            }
            EPidParameter::Ramp(self.integral_max)
          }
        }
      }
    }
  }

  pub fn reset_integral(&mut self) {
    self.integral = I16F16::ZERO
  }

  pub fn output_max(&self) -> I16F16 {
    self.output_max
  }
  pub fn output_min(&self) -> I16F16 {
    self.output_min
  }
  /// Update the PID controller, returning the new output value.
  pub fn update(&mut self, setpoint: I16F16, measurement: I16F16) -> I16F16 {
    let error = setpoint - measurement;
    let p = self.kp * error;

    let integral = (self.integral + error).clamp(self.integral_min, self.integral_max);
    self.integral = integral;

    let i = self.ki * integral;

    let delta_m = if self.ready {
      measurement - self.last_measurement
    } else {
      self.ready = true;
      I16F16::ZERO
    };
    self.last_measurement = measurement;

    let d = self.kd * delta_m;

    let result = p + i - d;
    result.clamp(self.output_min, self.output_max)
  }
  // update the pid controller with as inputs the requested shaft position, and the measered shaft position
  pub fn update_position(&mut self, setpoint: &ShaftPosition, measurement: &ShaftPosition) -> I16F16 {
    let error = setpoint.compare(measurement);
    let p = self.kp * error;

    let integral = (self.integral + error).clamp(self.integral_min, self.integral_max);
    self.integral = integral;

    let i = self.ki * integral;

    let delta_m = if self.ready {
      measurement.compare(&self.last_position)
    } else {
      self.ready = true;
      I16F16::ZERO
    };
    self.last_position.rotations = measurement.rotations;
    self.last_position.angle = measurement.angle;

    let d = self.kd * delta_m;

    let result = p + i - d;
    result.clamp(self.output_min, self.output_max)
  }
}

/// A fixed-point PD controller.
/// note that the time element is omitted. The delta time is very constant in the foc controller
/// This pd controller should be used for the torque and flux controllers
/// So this pd is only usable for the pid controller
#[derive(Clone)]
pub struct FocPd {
  kp: I16F16,
  kd: I16F16,
  last_measurement: I16F16,
  ready: bool,
}

impl FocPd {
  /// Create a new PID controller with the given gains.
  pub fn default() -> Self {
    FocPd::new(I16F16::ONE, I16F16::ZERO)
  }
  pub fn new(kp: I16F16, kd: I16F16) -> Self {
    Self {
      kp,
      kd,
      last_measurement: I16F16::ZERO,
      ready: false,
    }
  }

  /// Update the PID controller, returning the new output value.
  pub fn update(&mut self, setpoint: I16F16, measurement: I16F16) -> I16F16 {
    let error = setpoint - measurement;
    let p = self.kp * error;

    let delta_m = if self.ready {
      measurement - self.last_measurement
    } else {
      self.ready = true;
      I16F16::ZERO
    };
    self.last_measurement = measurement;

    let d = self.kd * delta_m;

    p - d
  }
}
