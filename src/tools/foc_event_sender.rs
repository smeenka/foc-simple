use crate::{COMMAND_QUEUE_NR, EVENT_QUEUE_LEN, FocEvent, FocSerialTx, foc::ECurrentMode};
use defmt::info;
use rtic_sync::channel::Receiver;

cfg_select! {
  feature = "api_cdnet" => {
    use crate::cdnet::CdnetPacket;
  }
  _ => {
    use crate::foc::EFocMode;
    use crate::{EFocCommand, EFocLimit, EFocMonitor, EPid, EPidParameter};
    use core::fmt::Write;
    use heapless::String;
  }
}

const MAX_MOTOR_NR: usize = COMMAND_QUEUE_NR - 1;

// for spec  see https://docs.simplefoc.com/commander_motor
pub struct FocEventSender<C: FocSerialTx> {
  // user request
  serial_tx: C,
  event_recv: Receiver<'static, FocEvent, EVENT_QUEUE_LEN>,
}

impl<C> FocEventSender<C>
where
  C: FocSerialTx,
{
  pub fn new(serial_tx: C, event_recv: Receiver<'static, FocEvent, EVENT_QUEUE_LEN>) -> Self {
    FocEventSender { serial_tx, event_recv }
  }
  /// Task for handling the event queue.
  /// Async is waited for incoming events, and one by one send to the serial port in a blocking way
  /// Be sure this task has low priority as it can block for a long time (5 ms) during sending of a packet
  pub async fn task(&mut self) {
    info!("Starting FocEventSender\r\n");
    loop {
      match self.event_recv.recv().await {
        Ok(m) => self.handle_event(m),
        Err(_) => (),
      }
    }
  }

  fn handle_event(&mut self, event: FocEvent) {
    cfg_select! {
      feature = "api_cdnet" => {
        // imp[lementation for api_cdnet]
        let mut packet = event;
        let buffer = CdnetPacket::prepare_return_packet(&mut packet);
        if let Err(_) = self.serial_tx.send(buffer) {
          info!("Error rcx");
        }
      }
      _ => {
        // implementation for textual ap for foc_simple web ui
        let (motor_nr, motor_event) = event;
        let mut msg: String<100> = String::new();
        match motor_event {
          EFocCommand::MotorInfo => {
            _ = core::write!(&mut msg, "?1: motor 1\r\n?2: motor 2\r");
          }
          EFocCommand::Pid(p, _) => {
            let (param, pid_id) = match p {
              EPid::CurrentD(pid_param) => (pid_param, "D"),
              EPid::Velocity(pid_param) => (pid_param, "V"),
              EPid::Angle(pid_param) => (pid_param, "A"),
            };
            let (pp, parm_id) = match param {
              EPidParameter::P(v) => (v, "P"),
              EPidParameter::I(v) => (v, "I"),
              EPidParameter::D(v) => (v, "D"),
              EPidParameter::Limit(v) => (v, "L"),
              EPidParameter::Ramp(v) => (v, "R"),
            };
            let result: f32 = pp.to_num();
            _ = core::write!(&mut msg, "{}{}{}{:.4}\r\n", motor_nr, pid_id, parm_id, result);
          }
          EFocCommand::Limit(l, _) => {
            let (pp, limit_id) = match l {
              EFocLimit::Current(v) => (v, "C"),
              EFocLimit::Voltage(v) => (v, "U"),
              EFocLimit::Velocity(v) => (v, "V"),
              EFocLimit::Acceleration(v) => (v, "A"),
              EFocLimit::BackEmfFactor(v) => (v, "B"),
            };
            let result: f32 = pp.to_num();
            _ = core::write!(&mut msg, "{}L{}{:.4}\r\n", motor_nr, limit_id, result);
          }
          EFocCommand::SensorOffset(s, _) => {
            let result: f32 = s.to_num();
            _ = core::write!(&mut msg, "{}SM{:.4}\r\n", motor_nr, result);
          }
          EFocCommand::MotionControl(m, _) => {
            let mode = match m {
              EFocMode::Torque => "0",
              EFocMode::Velocity(false) => "1",
              EFocMode::Angle(false) => "2",
              EFocMode::Velocity(true) => "3",
              EFocMode::Angle(true) => "4",
              _ => "6",
            };
            _ = core::write!(&mut msg, "{}C{}\r\n", motor_nr, mode);
          }
          EFocCommand::CurrentControl(m, _) => {
            let mode = match m {
              ECurrentMode::None => "0",
              ECurrentMode::BackEmfModel => "3",
              ECurrentMode::CurrentMeasure => "2",
              _ => "0",
            };
            _ = core::write!(&mut msg, "{}T{}\r\n", motor_nr, mode);
          }
          EFocCommand::EnableStatus(s, _) => {
            _ = core::write!(&mut msg, "{}E{}\r\n", motor_nr, if s { 1 } else { 0 });
          }
          EFocCommand::Monitor(EFocMonitor::Sample(samples), _) => {
            let len = samples.len() as isize - 1;
            _ = core::write!(&mut msg, "{:?}", motor_nr);
            let mut i = 0;
            for m in samples {
              if i < len {
                _ = core::write!(&mut msg, "{:.4}\t", m);
              } else {
                _ = core::write!(&mut msg, "{:.4}", m);
              }
              i += 1;
            }
            _ = core::write!(&mut msg, "{:?}\r\n", motor_nr);
          }
          _ => (),
        }
        let bytes = msg.as_bytes();
        _ = self.serial_tx.send(bytes);
      } // end of textual api implementation
    }
  }
}
