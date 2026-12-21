use crate::{
  COMMAND_QUEUE_LEN, COMMAND_QUEUE_NR, EFocLimit, EFocMonitor, EFocSimpleError, EPid, EPidParameter, EVENT_QUEUE_LEN,
  FocEvent, FocMotorEvent, Result, SERIAL_QUEUE_LEN,
};
use defmt::info;
use fixed::types::I16F16;
use rtic_sync::channel::{Receiver, Sender};

use crate::{
  EFocCommand,
  foc::{CalParams, ECurrentMode, EFocMode, EModulation},
};

const MAX_MOTOR_NR: usize = COMMAND_QUEUE_NR - 1;

#[derive(Clone, Debug, Copy, PartialEq)]
#[repr(usize)]
enum EFocModeLocal {
  Idle = 0,
  Calibration,
  Velocity,
  OpenLoopVelocity,
  Angle,
  Torque,
}

// for spec  see https://docs.simplefoc.com/commander_motor
pub struct FocCommandLine {
  // user request
  byte_recv: Receiver<'static, u8, SERIAL_QUEUE_LEN>,
  senders: [Sender<'static, EFocCommand, COMMAND_QUEUE_LEN>; MAX_MOTOR_NR],
  event_sender: Sender<'static, FocEvent, EVENT_QUEUE_LEN>, // only used to handle the ? command
  foc_mode: EFocModeLocal,
  param_c: Option<CalParams>,
  verbose: u32,
}

impl FocCommandLine {
  pub fn new(
    byte_recv: Receiver<'static, u8, SERIAL_QUEUE_LEN>,
    senders: [Sender<'static, EFocCommand, COMMAND_QUEUE_LEN>; MAX_MOTOR_NR],
    event_sender: Sender<'static, FocEvent, EVENT_QUEUE_LEN>,
  ) -> Self {
    FocCommandLine {
      byte_recv,
      senders,
      event_sender,
      foc_mode: EFocModeLocal::Idle,
      param_c: None,
      verbose: 0,
    }
  }
  /// Task for parsing the incoming byte stream from the serial port
  /// The bytes are parsed and transformed into FocCommands, which are pushed onto the command channel to the addressed motor
  pub async fn task(&mut self) {
    info!("Starting FocCommandLine\r\n");
    info!("See https://docs.simplefoc.com/commander_motor for the motor commands");
    let mut line = [0_u8; 128];
    let mut line_idx = 0;
    loop {
      match self.byte_recv.recv().await {
        Err(_e) => info!("Error while recieving bytes"),
        Ok(b) => match b {
          10 | 13 => {
            // skip CR or LF if on position 0. Thats the way to handle CRLF or LFCR
            if line_idx > 0 {
              if self.verbose & 2 == 2 {
                info!("Line:{:?}", &line[0..line_idx]);
              }
              if let Err(_e) = self.handle_line(&line[0..line_idx]) {
                if self.verbose & 1 == 1 {
                  info!("Error:  line:{:?}", &line[0..line_idx]);
                }
              };
              line_idx = 0
            }
          }
          _ => {
            line[line_idx] = b;
            if line_idx < line.len() - 2 {
              line_idx += 1;
            }
          }
        },
      }
    }
  }

  fn handle_line(&mut self, line: &[u8]) -> Result<()> {
    match core::str::from_utf8(line) {
      Ok(linestr) => {
        //info!("Line:{:?}", linestr);
        match &linestr[0..1] {
          "?" => {
            self.event_sender.try_send(FocMotorEvent {
              motor_nr: 0,
              event: EFocCommand::MotorInfo,
            });
            return Ok(());
          }
          _ => (),
        }
        if linestr.len() > 1 {
          self.parse_line(linestr)
        } else {
          Err(EFocSimpleError::SerialError)
        }
      }
      Err(_) => Err(EFocSimpleError::SerialError),
    }
  }

  fn parse_line(&mut self, m: &str) -> Result<()> {
    let motor_nr = match &m[0..1] {
      "0" => 0,
      "1" => 1,
      _ => return Err(EFocSimpleError::MotorNrError),
    };
    let command = match &m[1..2] {
      "Q" | "D" | "V" | "A" => self.handle_pid_param(m),
      "R" => Err(EFocSimpleError::NotImplementedYet),
      "I" => Err(EFocSimpleError::NotImplementedYet),
      "K" => Err(EFocSimpleError::NotImplementedYet),
      "S" => self.handle_sensor_offsets(m),
      "L" => self.handle_limits(m),
      "M" => self.handle_monitor(m),
      "C" => self.handle_motion_mode(m),
      "T" => self.handle_current_mode(m),
      "W" => self.handle_modulation(m),
      "F" => self.handle_init_foc(m),
      "E" => self.handle_motor_status(m),
      "p" => self.set_nr_poles(m, "Motor Poles count:"),
      _ => self.handle_target(m),
    };
    match command {
      Ok(c) => {
        if c != EFocCommand::EnableStatus(false, false) {
          if self.verbose & 4 == 4 {
            //info!("command:{:?}",&c);
          }
        }
        self.senders[motor_nr].try_send(c).ok();
        Ok(())
      }
      Err(e) => Err(e),
    }
  }

  fn handle_pid_param(&mut self, m: &str) -> Result<EFocCommand> {
    let value = match m.len() {
      1 | 2 => return Err(EFocSimpleError::SerialParseError),
      3 => I16F16::ZERO,
      _ => self.parse_float(&m[3..], "Pid Parameter")?,
    };
    let pid_param = match &m[2..3] {
      "P" => EPidParameter::P(value),
      "I" => EPidParameter::I(value),
      "D" => EPidParameter::D(value),
      "L" => EPidParameter::Limit(value),
      "R" => EPidParameter::Ramp(value),
      "F" => return Err(EFocSimpleError::NotImplementedYet),
      _ => return Err(EFocSimpleError::NotImplementedYet),
    };
    let pid = match &m[1..2] {
      "Q" => return Err(EFocSimpleError::NotImplementedYet),
      "D" => EPid::CurrentD(pid_param),
      "V" => EPid::Velocity(pid_param),
      "A" => EPid::Angle(pid_param),
      _ => return Err(EFocSimpleError::NotImplementedYet),
    };
    Ok(EFocCommand::Pid(pid, m.len() > 3))
  }

  fn handle_limits(&mut self, m: &str) -> Result<EFocCommand> {
    let value = match m.len() {
      1 | 2 => return Err(EFocSimpleError::SerialParseError),
      3 => I16F16::ZERO,
      _ => self.parse_float(&m[3..], "Limit")?,
    };

    let limit = match &m[2..3] {
      "C" => EFocLimit::Current(value),
      "U" => EFocLimit::Voltage(value),
      "V" => EFocLimit::Velocity(value),
      "A" => EFocLimit::Acceleration(value),
      _ => return Err(EFocSimpleError::NotImplementedYet),
    };
    //info!("Limit: {:?}", &limit);
    Ok(EFocCommand::Limit(limit, m.len() > 3))
  }
  fn handle_modulation(&mut self, m: &str) -> Result<EFocCommand> {
    if m.len() < 4 {
      return Err(EFocSimpleError::SerialParseError);
    }
    let modul = match &m[2..4] {
      "T0" => EModulation::Sinusoidal,
      "T1" => EModulation::Trapezoidal,
      "T2" => EModulation::SpaceVector,
      // "T3" => EModulation::Square, causes the motor to behave bad
      _ => return Err(EFocSimpleError::NotImplementedYet),
    };
    Ok(EFocCommand::Modulation(modul))
  }

  fn handle_sensor_offsets(&mut self, m: &str) -> Result<EFocCommand> {
    let value = match m.len() {
      1 | 2 => return Err(EFocSimpleError::SerialParseError),
      3 => I16F16::ZERO,
      _ => self.parse_float(&m[3..], "Sensor Offset")?,
    };
    match &m[2..3] {
      "M" => Ok(EFocCommand::SensorOffset(value, m.len() > 3)),
      _ => Err(EFocSimpleError::NotImplementedYet),
    }
  }
  fn handle_monitor(&mut self, m: &str) -> Result<EFocCommand> {
    let value = match m.len() {
      1 | 2 => return Err(EFocSimpleError::SerialParseError),
      3 => 0,
      _ => self.parse_integer(&m[3..], "Monitor")?,
    };
    let command = match &m[2..3] {
      "D" => EFocMonitor::DownSample(value as u32),
      "C" => EFocMonitor::Set([false; 7]),
      "S" => {
        if m.len() < 10 {
          return Err(EFocSimpleError::SerialParseError);
        }
        let mut var_set = [false; 7];
        for i in 0..7 {
          if &m[i + 3..i + 4] == "1" {
            var_set[i] = true;
          }
        }
        EFocMonitor::Set(var_set)
      }
      "G" => EFocMonitor::Get(I16F16::from_num(value)),
      "V" => {
        self.verbose = value as u32;
        info!("Set Verbose to:0x{:x}", value);
        return Err(EFocSimpleError::NotImplementedYet);
      }
      _ => return Err(EFocSimpleError::NotImplementedYet),
    };
    Ok(EFocCommand::Monitor(command, m.len() > 3))
  }

  fn handle_motor_status(&mut self, m: &str) -> Result<EFocCommand> {
    let enabled = match m.len() {
      2 => false, // getter case
      3 => match &m[2..3] {
        // setter case
        "0" => false,
        "1" => true,
        _ => return Err(EFocSimpleError::SerialParseError),
      },
      _ => return Err(EFocSimpleError::SerialParseError),
    };
    Ok(EFocCommand::EnableStatus(enabled, m.len() == 3))
  }

  fn handle_motion_mode(&mut self, m: &str) -> Result<EFocCommand> {
    let mode = match m.len() {
      3 => {
        // setter case
        match &m[2..3] {
          "D" | "T" | "5" | "6" => return Err(EFocSimpleError::NotImplementedYet),
          "0" => EFocMode::Torque,
          "1" => EFocMode::Velocity(false),
          "2" => EFocMode::Angle(false),
          "3" => EFocMode::Velocity(true),
          "4" => EFocMode::Angle(true),
          _ => return Err(EFocSimpleError::NotImplementedYet),
        }
      }
      _ => return Err(EFocSimpleError::SerialParseError),
    };
    Ok(EFocCommand::MotionControl(mode, true))
  }

  fn handle_current_mode(&mut self, m: &str) -> Result<EFocCommand> {
    let mode = match m.len() {
      3 => {
        // setter case
        match &m[2..3] {
          "0" => ECurrentMode::None,
          "1" => ECurrentMode::BackEmfModel,
          "2" => ECurrentMode::CurrentMeasure,
          _ => return Err(EFocSimpleError::NotImplementedYet),
        }
      }
      _ => return Err(EFocSimpleError::SerialParseError),
    };
    Ok(EFocCommand::CurrentControl(mode, true))
  }

  fn handle_init_foc(&mut self, m: &str) -> Result<EFocCommand> {
    match m.len() {
      3 => match &m[2..3] {
        "R" => Ok(EFocCommand::MotionControl(EFocMode::Calibration(None), true)),
        _ => Err(EFocSimpleError::NotImplementedYet),
      },
      _ => return Err(EFocSimpleError::SerialParseError),
    }
  }

  fn handle_target(&mut self, m: &str) -> Result<EFocCommand> {
    let value = self.parse_float(&m[1..], "Target")?;
    let mut velocity = None;
    let mut torque = None;

    let words = m.split(" ");
    let mut idx = 0;
    for word in words {
      match idx {
        0 => (),
        1 => torque = Some(self.parse_float(word, "Torque limit")?),
        2 => velocity = Some(self.parse_float(word, "Velocity limit")?),
        _ => (), // ignore the rest
      }
      idx += 1;
    }
    Ok(EFocCommand::Target(value, torque, velocity))
  }

  fn set_nr_poles(&mut self, word: &str, text: &str) -> Result<EFocCommand> {
    let f = self.parse_float(word, text)?;
    let poles = f.to_num();
    Ok(EFocCommand::NrPoles(poles))
  }

  fn parse_float(&mut self, word: &str, text: &str) -> Result<I16F16> {
    match word.parse::<I16F16>() {
      Err(_) => {
        info!("Error: For:{} unable to parse float:{}", text, word);
        Err(EFocSimpleError::SerialParseError)
      }
      Ok(f) => Ok(f),
    }
  }
  fn parse_integer(&mut self, word: &str, text: &str) -> Result<i32> {
    match word.parse::<i32>() {
      Err(_) => {
        info!("Error: For:{} unable to parse integer:{}", text, word);
        Err(EFocSimpleError::SerialParseError)
      }
      Ok(f) => Ok(f),
    }
  }
}
