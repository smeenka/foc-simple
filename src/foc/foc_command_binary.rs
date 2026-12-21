use defmt::info;
use fixed::types::{I6F26, I16F16};

use crate::{
  cdnet::CdnetPacket,
  foc::{
    ECurrentMode, EDir, EFocMode, PwmDriver,
    foc_simple::{ECalibrateState, FocSimple},
  },
};
/// The FocSimple implementation is split in several modules, to make the code more readable
/// This module contains the user interface API interaction functions
impl<D> FocSimple<D>
where
  D: PwmDriver,
{
  // user interface commands
  pub fn handle_command_queue(&mut self) {
    if let Ok(mut message) = self.command_queue.try_recv() {
      match message.sub_function() {
        0 | 1 => {
          info!("Reading register:{}", &message.register());
          match message.register() {
            0x00 => {
              let val = if self.foc_pwm.enabled() { 1 } else { 0 };
              message.add_u8(val);
            }
            0x01 => {
              let val = match self.foc_mode {
                EFocMode::Idle => 0,
                EFocMode::Velocity(false) => 1,
                EFocMode::Angle(_) => 2,
                EFocMode::Torque => 3,
                EFocMode::Velocity(true) => 4,
                EFocMode::Calibration(_) => 10,
                EFocMode::Error(_) => 99,
              };
              message.add_u8(val);
            }
            0x02 => {
              let val = self.current_mode.clone() as u8;
              message.add_u8(val);
            }
            0x04 => message.add_i16f16(self.target),
            0x20 => message.add_i16f16(self.speed_acc * 100),
            0x24 => message.add_i16f16(self.velocity_limit()),
            0x40 => message.add_i32(self.shaft_position_act.get_rotations()),
            0x44 => message.add_i16f16(I16F16::from_num(self.shaft_position_act.get_angle())),
            0x48 => message.add_i16f16(self.velocity),
            0x4C => message.add_i16f16(self.electrical_offset),
            0x50 => message.add_u8(self.nr_poles as u8),
            0x52 => message.add_i16f16(self.back_emf_factor * 1000),
            0x80 => self.pid_angle.serialize(&mut message),
            0x98 => self.pid_velocity.serialize(&mut message),
            0xB0 => self.pid_torque.serialize(&mut message),
            0xC8 => self.pid_current_d.serialize(&mut message),
            0xFF => message.add_u8(self.monitor_mask),
            _ => message.set_error(1),
          };
          _ = self.event_queue.try_send(message.take_packet());
        }
        0x20 | 0xA0 => {
          self.handle_setvalue(&mut message);
          if message.with_response() {
            _ = self.event_queue.try_send(message.take_packet());
          }
        }
        _ => (),
      }
    }
  }

  fn handle_setvalue(&mut self, mut message: &mut CdnetPacket) {
    info!("Writing register:{}", &message.register());
    message.mark_write_return();
    match message.register() {
      0x00 => match message.fetch_u8() {
        0 => self.foc_pwm.set_enabled(false),
        1 => self.foc_pwm.set_enabled(true),
        _ => message.set_error(1),
      },
      0x01 => {
        let mode = match message.fetch_u8() {
          0 => EFocMode::Idle,
          1 => EFocMode::Velocity(false),
          2 => EFocMode::Angle(false),
          3 => EFocMode::Torque,
          4 => EFocMode::Velocity(true),
          10 => EFocMode::Calibration(None),
          _ => {
            message.set_error(1);
            self.foc_mode.clone()
          }
        };
        if !message.has_error() {
          self.set_foc_mode(mode);
        }
      }
      0x02 => {
        let mode = match message.fetch_u8() {
          0 => ECurrentMode::None,
          1 => ECurrentMode::BackEmfModel,
          2 => ECurrentMode::CurrentMeasure,
          _ => {
            message.set_error(1);
            self.current_mode.clone()
          }
        };
        if !message.has_error() {
          self.current_mode = mode;
        }
      }
      0x04 => self.set_target(message.fetch_i16f16()),
      0x20 => self.speed_acc = message.fetch_i16f16() / 100,
      0x24 => self.set_velocity_limit(message.fetch_i16f16()),
      0x40 => self.shaft_position_act.set_rotations(message.fetch_i32()),
      0x44 => {
        let angle = I16F16::from_num(message.fetch_i16()) / 1000;
        self.shaft_position_act.set_angle(I6F26::from_num(angle));
      }
      0x4C => self.electrical_angle = message.fetch_i16f16(),
      0x50 => self.set_nr_poles(message.fetch_u8()),
      0x52 => self.set_back_emf_factor(message.fetch_i16f16()),
      0x80 => self.pid_angle.deserialize(&mut message),
      0x98 => self.pid_velocity.deserialize(&mut message),
      0xB0 => self.pid_torque.deserialize(&mut message),
      0xC8 => self.pid_current_d.deserialize(&mut message),
      0xFF => self.monitor_mask = message.fetch_u8(),
      _ => message.set_error(1),
    };
  }

  pub fn set_foc_mode(&mut self, mode: EFocMode) {
    info!("Set Foc mode:");
    self.foc_mode = mode;
    self.target = I16F16::ZERO;
    self.voltage_d = I16F16::ZERO;
    self.voltage_request = self.target;
    self.voltage_d = I16F16::ZERO;

    match &self.foc_mode {
      EFocMode::Calibration(param) => match param {
        Some(p) => {
          self.electrical_offset = p.zero;
          self.angle_inversed = p.dir == EDir::Ccw;
          self.foc_mode = EFocMode::Idle;
        }
        None => {
          self.angle_inversed = false;
          self.calibration_state = ECalibrateState::Init;
        }
      },
      EFocMode::Angle(_param) => {
        self.shaft_position_act.set_rotations(0);
      }
      EFocMode::Velocity(_) => {
        info!("Set Foc mode: Velocity");
        self.speed_act = I16F16::ZERO;
        self.speed_delta_inc = I6F26::ZERO;
      }
      EFocMode::Torque => (),
      EFocMode::Idle => (),
      EFocMode::Error(_e) => (),
    }
    self.shaft_position_req = self.shaft_position_act.clone();
  }

  fn sensor_offset(&mut self, offset: I16F16, do_set: bool) -> I16F16 {
    if do_set {
      self.electrical_offset = offset.abs();
      self.angle_inversed = offset.is_negative();
    }
    if self.angle_inversed {
      self.electrical_offset * -I16F16::ONE
    } else {
      self.electrical_offset
    }
  }
}
