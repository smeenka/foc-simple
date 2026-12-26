use fixed::types::{I6F26, I16F16, I48F16};
use foc::park_clarke::{ThreePhaseBalancedReferenceFrame, clarke, park};

#[cfg(feature = "api_cdnet")]
use crate::cdnet::CdnetPacket;
use crate::foc::ECurrentMode;
use crate::foc::foc_pwm::FocPwm;
use crate::{COMMAND_QUEUE_LEN, EVENT_QUEUE_LEN, FocCommand};
use crate::{
  EFocSimpleError, FocEvent, Result, ShaftPosition,
  foc::{EFocMode, PwmDriver},
  tools::foc_pid::FocPid,
};

use rtic_sync::channel::{Receiver, Sender};

/// The FocSimple implementation is split in several modules, to make the code more readable
/// This module contains the struct definition and the actual foc code.
/// Note that all public functions can be and will be used in a concurrent way.
/// The library itself does not contain any guard against this concurrent access by design.
/// Assumed is that the library is used as a shared resource in RTIC, and that the concurrent access
/// is guarded by RTIC.
/// If one does not want to use RTIC for whatever reason, one has to provide a mechanisme for concurrent access.
pub struct FocSimple<D: PwmDriver> {
  pub(crate) motor_nr: usize,
  // user control
  pub(crate) command_queue: Receiver<'static, FocCommand, COMMAND_QUEUE_LEN>,
  pub(crate) event_queue: Sender<'static, FocEvent, EVENT_QUEUE_LEN>,
  // internal state for the velocity controller
  pub(crate) speed_acc: I16F16, // in rad/100 ms
  pub(crate) speed_act: I16F16,
  pub(crate) speed_delta_inc: I6F26, // the increment at each step of the inner loop of the requested angle
  pub(crate) speed_delta_max: I6F26, // the maximum speed increment in angle mode
  // output of the velocity controller
  pub(crate) velocity: I16F16, // rad / s. Filtered with a lowpass filter of ca 10 Hrz
  pub(crate) velocity_limit_delta: I6F26, // the max angle increase per inner loop step
  // input state for the mode controller
  pub(crate) target: I16F16,
  pub(crate) shaft_position_req: ShaftPosition,
  // internal state for the mode controller
  pub(crate) nr_poles: u8,
  pub(crate) inner_loop_hz: i32, // inner loop frequency in hz
  pub(crate) shaft_position_act: ShaftPosition,
  pub(crate) electrical_offset: I16F16, // offset of the angle sensor with respect to the poles of the motor in radians.
  pub(crate) pid_angle: FocPid,
  pub(crate) pid_velocity: FocPid,
  pub(crate) pid_torque: FocPid,
  pub(crate) foc_mode: EFocMode,
  pub(crate) angle_inversed: bool,
  pub(crate) temp: I16F16,
  pub(crate) calibration_state: ECalibrateState,

  // Output state for the mode controller, input state for the current controller
  pub(crate) voltage_request: I16F16,
  pub(crate) electrical_angle: I16F16,

  // internal state for the current controller
  pub(crate) foc_pwm: FocPwm<D>,
  pub(crate) current_mode: ECurrentMode,
  pub(crate) voltage_d: I16F16,
  pub(crate) current_u: I16F16,
  pub(crate) current_v: I16F16,
  pub(crate) back_emf_factor: I16F16,
  pub(crate) back_emf_calc: I16F16,
  pub(crate) pid_current_d: FocPid,

  // hall sensor related state
  pub(crate) hall_error_count: usize,
  hall_step_idx: u8,  // the lowlevel hall state from 0 upto 5 are valid
  hall_step_base: u8, // After eah full state transition ( 6 hall steps, this will increment or decrement)
  hall_step_prev: u8,
  hall_step_max: u8,      // nr_poles * 6
  hall_step_angle: I6F26, // current calculated hall angle
  // monitoring
  pub(crate) monitor_mask: u8,
  pub(crate) monitor_reload: u32,
  pub(crate) monitor_count: i32,
  pub(crate) monitor_tick: u16,

  #[cfg(feature = "api_cdnet")]
  pub(crate) monitor_packet0: Option<CdnetPacket>,
  #[cfg(feature = "api_cdnet")]
  pub(crate) monitor_packet1: Option<CdnetPacket>,
  #[cfg(feature = "api_cdnet")]
  pub(crate) monitor_packet2: Option<CdnetPacket>,
  pub(crate) monitor_set: [bool; 7],
}

#[derive(Debug)]
#[repr(u8)]
pub(crate) enum ECalibrateState {
  Init = 0,
  FindDirection,
  FindOffset,
  ReturnToStart,
}

impl<D> FocSimple<D>
where
  D: PwmDriver,
{
  pub fn new(
    command_queue: Receiver<'static, FocCommand, COMMAND_QUEUE_LEN>,
    event_queue: Sender<'static, FocEvent, EVENT_QUEUE_LEN>,
    foc_pwm: FocPwm<D>,
  ) -> FocSimple<D> {
    FocSimple {
      motor_nr: 1,
      command_queue,
      event_queue,

      // internal state for the velocity controller
      speed_acc: I16F16::ONE, // in rad/100 ms default 100 rad/sec2
      speed_act: I16F16::ZERO,
      speed_delta_inc: I6F26::ONE / 25000,
      speed_delta_max: I6F26::ONE / 25000,
      // output of the velocity controller
      velocity: I16F16::ZERO, // in rad per second
      // input state for the mode controller
      target: I16F16::ZERO,
      shaft_position_req: ShaftPosition::new(),

      // internal state for the mode controller
      nr_poles: 1,
      inner_loop_hz: 5_000,
      shaft_position_act: ShaftPosition::new(),
      velocity_limit_delta: I6F26::ONE / 100, // default 50 rad/sec
      electrical_offset: I16F16::ZERO,
      pid_angle: FocPid::default(),
      pid_velocity: FocPid::default(),
      pid_torque: FocPid::default(),
      foc_mode: EFocMode::Idle,
      temp: I16F16::ZERO,
      calibration_state: ECalibrateState::Init,
      angle_inversed: false,

      // Output state for the mode controller, input state for the current controller
      voltage_request: I16F16::ZERO,
      electrical_angle: I16F16::ZERO,

      // internal state for the current controller
      foc_pwm,
      current_mode: ECurrentMode::None,
      voltage_d: I16F16::ZERO,
      current_u: I16F16::ZERO,
      current_v: I16F16::ZERO,
      back_emf_factor: I16F16::ZERO,
      back_emf_calc: I16F16::ZERO,
      pid_current_d: FocPid::new(I16F16::ZERO, I16F16::ZERO, I16F16::ZERO),

      // hall sensor related state
      hall_error_count: 9,
      hall_step_idx: 0,  // the lowlevel hall state from 0 upto 5 are valid
      hall_step_base: 0, // After eah full state transition ( 6 hall steps, this will increment or decrement)
      hall_step_max: 6,  // nr_poles * 6
      hall_step_prev: 0,
      hall_step_angle: I6F26::ONE / 6,
      // monitoring
      monitor_mask: 0,
      monitor_count: 1,
      monitor_reload: 0, // default OFF
      monitor_tick: 0,
      #[cfg(feature = "api_cdnet")]
      monitor_packet0: None,
      #[cfg(feature = "api_cdnet")]
      monitor_packet1: None,
      #[cfg(feature = "api_cdnet")]
      monitor_packet2: None,
      monitor_set: [false; 7],
    }
  }

  pub fn set_motor_nr(&mut self, nr: usize) {
    self.motor_nr = nr
  }

  /// Set the target value
  /// Angle mode: set the position. The actual position is never reset, so beware that after velocity or torque mode, the amount of rotations can be vast
  /// Torque mode: set the torque in range torque_limit_neg .. torque_limit_pos
  pub fn set_target(&mut self, target: I16F16) {
    self.target = target;
    match self.foc_mode {
      EFocMode::Angle(_) => self.shaft_position_req.set_position(I48F16::from_num(target)),
      EFocMode::Torque => {
        self.target = target.clamp(I16F16::NEG_ONE, I16F16::ONE);
      }
      _ => (),
    }
  }
  /// Angle mode: set the position with shaft position. Can be positive or negative
  /// Angle wil be set immediatly. Speed of change can be regulated with torque limit
  pub fn set_position(&mut self, position: ShaftPosition) {
    if let EFocMode::Angle(_) = self.foc_mode {
      self.shaft_position_req = position;
    }
  }
  pub fn set_nr_poles(&mut self, nr: u8) {
    if let EFocMode::Idle = self.foc_mode {
      self.nr_poles = nr;
      self.hall_step_max = nr as u8 * 6;
      self.hall_step_angle = I6F26::TAU / (self.hall_step_max as i32);
    }
  }
  pub fn set_enabled(&mut self, enabled: bool) {
    self.foc_pwm.set_enabled(enabled);
  }
  pub fn set_velocity_limit(&mut self, limit: I16F16) {
    let l = limit.clamp(I16F16::ZERO, I16F16::MAX);
    self.velocity_limit_delta = self.calculate_speed_delta_inc(l);
  }
  pub fn velocity_limit(&self) -> I16F16 {
    let result = I16F16::from_num(self.velocity_limit_delta);
    result * self.inner_loop_hz / I16F16::TAU
  }
  /// return the busy flag, to see if the calibration is finished, or the target angle is reached
  pub fn is_idle(&self) -> bool {
    self.foc_mode == EFocMode::Idle
  }
  pub fn set_inner_loop_hz(&mut self, hz: usize) {
    self.inner_loop_hz = hz as i32;
  }
  pub fn get_velocity(&self) -> I16F16 {
    self.velocity
  }
  pub fn get_position_act(&self) -> &ShaftPosition {
    &self.shaft_position_act
  }
  pub fn get_position_req(&self) -> &ShaftPosition {
    &self.shaft_position_req
  }
  pub fn set_position_req(&mut self, req: ShaftPosition) {
    self.shaft_position_req = req;
  }
  pub fn set_back_emf_factor(&mut self, factor: I16F16) {
    self.back_emf_factor = (factor.clamp(I16F16::ZERO, I16F16::ONE * 100)) / 1000;
  }
  pub fn set_current_mode(&mut self, mode: ECurrentMode) {
    self.current_mode = mode;
  }

  /// Update the state of the foc controller. as fast as possible
  /// In the foc_mode step the voltage_request (voltage_q) is calculated
  /// In the current mode step the voltage_d is calculatated
  /// Finally in the output stage, voltage_q_ and voltage_d with the sinus and cosinus ot the
  /// current electrical angle is send to the pwm_driver output stage
  pub fn update_foc(&mut self) -> Result<()> {
    // First calculate the voltage_request from the foc mode (voltage, angle or torque)
    match &self.foc_mode {
      EFocMode::Idle => self.voltage_request = I16F16::ZERO,
      EFocMode::Error(e) => return Err(e.clone()),
      EFocMode::Calibration(_) => self.do_calibration()?,
      EFocMode::Angle(_) => {
        // Compare actual position with requested
        self.voltage_request = self
          .pid_angle
          .update_position(&self.shaft_position_req, &self.shaft_position_act);
      }
      EFocMode::Velocity(true) => {
        // note that in sensorless mode the shaft_position_req is the electrical angle of the shaft
        let delta_electrical_angle = (self.nr_poles as i32) * self.speed_delta_inc;
        self.shaft_position_req.inc(delta_electrical_angle); // increment requested angle in rad/s
        // set the torque with the torque limit function
        self.electrical_angle = I16F16::from_num(self.shaft_position_req.get_angle());
        self.voltage_request = self.pid_velocity.output_max();
      }
      EFocMode::Velocity(false) => {
        // increment the requested shaft position, but only if the diff with the actual shaft position is not too big
        let diff = self.shaft_position_req.compare(&self.shaft_position_act);
        if diff.abs() < I16F16::PI {
          let delta_angle = self.speed_delta_inc;
          self.shaft_position_req.inc(delta_angle);
        }
        self.voltage_request = self
          .pid_velocity
          .update_position(&self.shaft_position_req, &self.shaft_position_act);
      }
      EFocMode::Torque => {
        // first calculate the requested voltage based on the velocity limit.
        // Than limit  the torque to the target value
        let diff = self.shaft_position_req.compare(&self.shaft_position_act);
        if diff.abs() < I16F16::PI {
          let delta_angle = if self.target >= 0 {
            self.velocity_limit_delta
          } else {
            self.velocity_limit_delta * -1
          };
          self.shaft_position_req.inc(delta_angle);
        }
        let (min, max) = if self.target >= 0 {
          (self.target * -1, self.target)
        } else {
          (self.target, self.target * -1)
        };
        self.voltage_request = self
          .pid_torque
          .update_position(&self.shaft_position_req, &self.shaft_position_act)
          .clamp(min, max);
      }
    }
    // be sure to limit the requested torque voltage to the given limits

    // sin and cos needed for both the forward loop (v_q, v_d) to pwm, as for the reverse (measured current to i_1, idt
    let (sin_angle, cos_angle) = cordic::sin_cos(self.electrical_angle);

    // Then calculate the voltage_d from the currentmode
    self.voltage_d = match self.current_mode {
      ECurrentMode::None => I16F16::ZERO,
      ECurrentMode::BackEmfModel => self.back_emf_calc,
      ECurrentMode::CurrentMeasure => {
        let twophase_frame = clarke(ThreePhaseBalancedReferenceFrame {
          a: self.current_u,
          b: self.current_v,
        });
        let rotation_frame = park(cos_angle, sin_angle, twophase_frame);
        self.pid_current_d.update(I16F16::ZERO, -1 * rotation_frame.d)
      }
    };
    // send the values to the output stage
    self
      .foc_pwm
      .update_pwm(sin_angle, cos_angle, self.voltage_request, self.voltage_d)
  }

  /// Calculate the direction of the sensor in relation to the direction of the motor
  /// And the position of the sensor
  /// If needed invert the direction of the sensor
  /// The function will adjust the electrical angle, and the requested and actual shaft position
  fn do_calibration(&mut self) -> Result<()> {
    let req = &self.shaft_position_req;
    let act = &self.shaft_position_act;

    match self.calibration_state {
      ECalibrateState::Init => {
        self.shaft_position_req.reset();
        self.shaft_position_act.reset();
        self.angle_inversed = false;
        self.electrical_offset = I16F16::ZERO;
        self.calibration_state = ECalibrateState::FindDirection;
      }
      ECalibrateState::FindDirection => {
        // state end condition after exact 1 electrical turn
        if req.rotations > 1 {
          // check motor did move
          if act.rotations == 0 && act.angle == I16F16::ZERO {
            self.calibration_state = ECalibrateState::Init;
            self.foc_mode = EFocMode::Error(EFocSimpleError::NoMotorMovement);
            //info!("No motor movement detected");
          } else {
            // set the direction
            if act.get_position() < 0 {
              // reverse the direction in the driver. Motor must run in the same dir as the sensor
              //info!("Direction inversed");
              self.angle_inversed = true
            } else {
              //info!("Direction not inversed");
              self.angle_inversed = false
            }
            self.calibration_state = ECalibrateState::FindOffset;
          }
        } else {
          // rotate with 10 rad/sec positive
          self.shaft_position_req.inc((I6F26::ONE * 10) / self.inner_loop_hz);
        }
      }
      ECalibrateState::FindOffset => {
        // state end condition after exact 2 electrical turns + 3/4 TAU
        if req.rotations > 2 && req.angle > 3 * I16F16::FRAC_TAU_4 {
          // determin electrical offset with current offset == 0
          let mut offset = I16F16::from_num(self.shaft_position_act.get_angle()) * (self.nr_poles as i32);
          // normalize to 0 .. TAU
          while offset > I16F16::TAU {
            offset -= I16F16::TAU;
          }
          self.electrical_offset = offset;
          self.calibration_state = ECalibrateState::ReturnToStart;
          //info!("Electrical offset:{}", self.electrical_offset);
        } else {
          // rotate with 10 rad/sec positive
          self.shaft_position_req.inc((I6F26::ONE * 10) / self.inner_loop_hz);
        }
      }
      ECalibrateState::ReturnToStart => {
        // end conditions at start positon plu TAU/2
        if req.rotations == 0 && req.angle < I16F16::FRAC_TAU_2 {
          self.foc_mode = EFocMode::Idle;
          // correct the actual shaft angle.
          let curr_angle = self.shaft_position_act.get_angle();
          self.electrical_angle = I16F16::from_num(curr_angle) * (self.nr_poles as i32) - self.electrical_offset;
          //info!("Calibration finished");
          return Ok(());
        } else {
          // rotate with 10 rad/sec negative
          self.shaft_position_req.inc((I6F26::ONE * -10) / self.inner_loop_hz);
        }
      }
    }
    self.electrical_angle = I16F16::from_num(self.shaft_position_req.get_angle());
    self.voltage_request = if self.target == 0 {
      I16F16::ONE / 4
    } else {
      self.target.abs()
    };
    Ok(())
  }

  /// If working with an angle senser, update the actual shaft position with the measured angle
  /// The given measured angle should be in range 0..TAU
  pub fn update_angle_from_sensor(&mut self, measured_angle: I16F16) {
    let angle = I6F26::from_num(measured_angle);
    self.shaft_position_act.update_shaft_angle(angle);
    self.electrical_angle = measured_angle * (self.nr_poles as i32) - self.electrical_offset;
  }

  /// If working with digital hall sensors, update the actual shaft position from the given logical hall state
  /// The given hall state can have values 0, 1, 2, 3, 4. 5. All other values are invalid
  /// From the previous hall state and the current hall state it is evaluated if the step is valid, and if so
  /// the direction of the step (CC or CCW)
  pub fn update_angle_from_hall(&mut self, hall_state: i8) {
    if hall_state < 0 {
      self.hall_error_count += 1;
      //info!("Error Invalid hall state {}", hall_state,);
    } else {
      let prev = self.hall_step_prev;
      self.hall_step_prev = hall_state as u8;

      match hall_state {
        0 => {
          if prev == 5 {
            self.hall_step_base += 6;
            if self.hall_step_base >= self.hall_step_max {
              self.hall_step_base = 0;
            }
          } else if prev != 1 {
            //info!("Error change new:{} old:{}", hall_state, prev);
            self.hall_error_count += 1;
          }
        }
        5 => {
          if prev == 0 {
            if self.hall_step_base < 6 {
              self.hall_step_base = self.hall_step_max - 6;
            } else {
              self.hall_step_base -= 6;
            }
          } else if prev != 4 {
            //info!("Error change new:{} old:{}", hall_state, prev);
            self.hall_error_count += 1;
          }
        }
        _ => (),
      };

      let hall_state_idx = self.hall_step_base + hall_state as u8;
      // calculate the angle
      let mut angle = self.hall_step_angle * hall_state_idx as i32;
      if self.angle_inversed {
        angle = I6F26::TAU - angle;
      }
      self.shaft_position_act.update_shaft_angle(angle);
      self.electrical_angle = I16F16::from_num(angle) * (self.nr_poles as i32) - self.electrical_offset;
    }
  }

  /// If the current mode is ECurrentMode::CurrentMeasure update the measured current for 2 phases u and v
  /// The given values should be should be normalized between 0 and 1.
  /// Eg for a 12 bits analog measurement in the app code one should:
  /// let mut current_u = I16F16::from_num(measured_value);
  /// current_u = current_u / 4048;
  pub fn update_current_u_v(&mut self, current_u: I16F16, current_v: I16F16) {
    self.current_u = current_u;
    self.current_v = current_v;
  }
}
