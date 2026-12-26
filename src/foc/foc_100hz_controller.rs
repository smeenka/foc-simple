use fixed::types::{I6F26, I16F16, I32F32};

use crate::foc::{ECurrentMode, PwmDriver, foc_simple::FocSimple};

#[cfg(not(feature = "api_cdnet"))]
use crate::{EFocCommand, EFocMonitor};
#[cfg(not(feature = "api_cdnet"))]
use heapless::Vec;

/// The FocSimple implementation is split in several modules, to make the code more readable
/// This module contains the function to execute at exact 100 hz:
/// calculate the velocity from the acceleration, calculate the deltas for the shaft updates
/// calculate the back_emf_factor, from the raw (unfiltered) velocity
/// provide the monitoring functions
impl<D> FocSimple<D>
where
  D: PwmDriver,
{
  /// This function should be called inside a timer interrupt with exact 100hz
  pub fn update_100hz(&mut self) {
    // calculate the actual speed from the acceleration and requested speed
    let req = self.target;
    if self.speed_acc == 0 {
      self.set_speed_act(req);
    } else {
      let mut act = self.speed_act;
      if act > req {
        act -= self.speed_acc;
        if act < req {
          act = req;
        }
      } else if act < req {
        act += self.speed_acc;
        if act > req {
          act = req;
        }
      } // do nothing if equal
      self.set_speed_act(act);
    }
    // calculate and filter the velocity from the shaft velocity
    let position_delta = self.shaft_position_act.delta();
    let velocity_raw = 100 * position_delta; // in revolutions  per second
    // filter the velocity with a low pass filter
    self.velocity = (velocity_raw + 19 * self.velocity) / 20;
    self.back_emf_calc = match self.current_mode {
      ECurrentMode::BackEmfModel => {
        (velocity_raw.abs() * self.back_emf_factor * I16F16::NEG_ONE).clamp(I16F16::NEG_ONE / 2, I16F16::ZERO)
      }
      _ => I16F16::ZERO,
    };
    cfg_select! {
      feature = "api_cdnet" => {
        use crate::cdnet::CdnetPacket;

        // monitor stuff
        self.monitor_tick += 1;
        if self.monitor_tick == u16::MAX {
          self.monitor_tick = 0;
        }
        if self.monitor_mask & 0x1 == 1 {
          if self.monitor_packet0.is_none() {
            self.monitor_packet0 = Some(CdnetPacket::graph_packet(0x20, 0, self.monitor_tick));
          }
          if let Some(mut p) = self.monitor_packet0.take() {
            let angle = I16F16::from_num(self.shaft_position_act.get_angle()) * 1000;
            let angle1000: i16 = angle.to_num();
            p.add_i16(angle1000);
            if p.idx() >= 30 {
              // 32 payload bytes and 5 message bytes
              _ = self.event_queue.try_send(p.take_packet());
            } else {
              self.monitor_packet0 = Some(p);
            }
          }
        }
        if self.monitor_mask & 0x2 == 2 {
          if self.monitor_tick % 10 == 0 {
            if self.monitor_packet1.is_none() {
              self.monitor_packet1 = Some(CdnetPacket::graph_packet(0x20, 1, self.monitor_tick));
            }
            if let Some(mut p) = self.monitor_packet1.take() {
              let vel100 = self.velocity * 100;
              let vel100: i16 = vel100.to_num();
              p.add_i16(vel100);
              p.add_i32(self.get_position_act().get_rotations());
              _ = self.event_queue.try_send(p.take_packet());
            }
          } // every 100 ms
        } //monitor enabled
        if self.monitor_mask & 0x4 == 4 {
          if self.monitor_packet2.is_none() {
            self.monitor_packet2 = Some(CdnetPacket::graph_packet(0x20, 2, self.monitor_tick));
          }
          if let Some(mut p) = self.monitor_packet2.take() {
            let volt_q_mv: i16 = (self.voltage_request * 1000).to_num();
            let volt_d_mv: i16 = (self.voltage_d * 1000).to_num();
            p.add_i16(volt_q_mv);
            p.add_i16(volt_d_mv);
            if p.idx() >= 30 {
              // 32 payload bytes and 5 message bytes
              _ = self.event_queue.try_send(p.take_packet());
            } else {
              self.monitor_packet2 = Some(p);
            }
          }
        }
      } // end of conditional code for feature api_cdnet
      _ => {
        // (default) textual interface for monitoring
        if self.monitor_reload > 0 {
          self.monitor_count -= 1;
          if self.monitor_count <= 0 {
            // reload monitor counter
            self.monitor_count = self.monitor_reload as i32;
            let mut result = Vec::new();
            for i in 0..7 {
              if self.monitor_set[i] {
                _ = result.push(match i {
                  0 => self.target,
                  1 => self.voltage_request,
                  2 => self.voltage_d,
                  3 => self.current_u,
                  4 => self.current_v,
                  5 => self.velocity,
                  6 => I16F16::from_num(self.shaft_position_act.angle),
                  _ => I16F16::ZERO,
                });
              }
            }
            _ = self
              .event_queue
              .try_send((self.motor_nr, EFocCommand::Monitor(EFocMonitor::Sample(result), false)));
          }
        } // end of textual monitor implementation
      }
    }
  }

  // set the actual speed, and calculate the speed_delta, with high precision
  fn set_speed_act(&mut self, act: I16F16) {
    self.speed_act = act;
    self.speed_delta_inc = self.calculate_speed_delta_inc(act);
  }
  //  calculate the speed_delta, from the speed, with high precision
  pub(crate) fn calculate_speed_delta_inc(&mut self, speed: I16F16) -> I6F26 {
    let act_64 = I32F32::from_num(speed);
    // keep precision by doing the divide with 32 fractional bits
    let act_fraction = act_64 / (self.inner_loop_hz as i64);
    // transform to 26 bits fraction. Incoming speed is in revolutions /sec. Transform to TAU /sec
    I6F26::from_num(act_fraction) * I6F26::TAU
  }
}
