#![no_std]
#![allow(dead_code)]
pub use crate::tools::foc_event_sender::FocEventSender;
pub use crate::tools::shaft_position::ShaftPosition;

#[cfg(feature = "api_cdnet")]
pub mod cdnet;

pub mod foc;
pub mod tools;

pub const CD_MESSAGE_LEN: usize = 32;
pub const CD_PACKET_LEN: usize = 37;
pub const SERIAL_QUEUE_LEN: usize = 50; // serial rcx bytes
pub const EVENT_QUEUE_LEN: usize = 10; // events to the user interface
pub const COMMAND_QUEUE_LEN: usize = 10; // commands from the user interface

cfg_select! {
  feature = "motors_2" => {
    pub const COMMAND_QUEUE_NR: usize = 3; // channel 0 for application, 1 for motor 1 etc 
  }
  feature = "motors_3" => {
    pub const COMMAND_QUEUE_NR: usize = 4; // channel 0 for application, 1 for motor 1 
  }
  feature = "motors_4" => {
    pub const COMMAND_QUEUE_NR: usize = 5; // channel 0 for application, 1 for motor 1  
  }
  _ => {
    pub const COMMAND_QUEUE_NR: usize = 2; // channel 0 for application, 1 for motor 1 
  }
}

pub trait FocSerialTx {
  fn send(&mut self, buffer: &[u8]) -> Result<()>;
}

cfg_select! {
  feature = "api_cdnet" => {
    // implementation for the cdnet  APi, binary
    pub use crate::cdnet::CdnetPacket;
    pub type FocCommand = CdnetPacket;
    pub type FocEvent = [u8; CD_PACKET_LEN];
  }
  _ => {
    // implementation for the foc_simple APi, text based
    use crate::foc::{ECurrentMode, EFocMode, EModulation};
    use fixed::types::I16F16;
    use heapless::Vec;

    pub type FocCommand = EFocCommand;
    pub type FocEvent = (usize, EFocCommand); // tuple of motor number and returned EFocCommand
    pub use crate::tools::foc_command_line::FocCommandLine;

    #[derive(Clone, Debug, Copy, PartialEq)]
    pub enum EPidParameter {
      P(I16F16),     // proportional gain
      I(I16F16),     // integration gain
      D(I16F16),     // derivative gain
      Limit(I16F16), // voltage_Q limit
      Ramp(I16F16),  // integration boundaries
    }

    #[derive(Clone, Debug, Copy, PartialEq)]
    pub enum EPid {
      CurrentD(EPidParameter),
      Velocity(EPidParameter),
      Angle(EPidParameter),
    }

    #[derive(Clone, Debug, PartialEq)]
    pub enum EFocLimit {
      Current(I16F16),      // current limit,
      Voltage(I16F16),      // voltage_q limit. Implemented inside a pid
      Velocity(I16F16),     // abs velocity limit in radians/sec
      Acceleration(I16F16), // acceleration limit in velocity mode in radians/sec2
      BackEmfFactor(I16F16), // back emf factor for current feedbakc with backemf correction
    }

    #[derive(Clone, Debug, PartialEq)]
    pub enum EFocMonitor {
      DownSample(u32), // down sample. 0 is off
      Set([bool; 7]),  // enable /disable the 7 7 monitored variablen
      Get(I16F16),     // request to return a monitor value
      Sample(Vec<I16F16, 7>),
    }

    #[derive(Clone, Debug, PartialEq)]
    pub enum EFocCommand {
      MotorInfo,
      Pid(EPid, bool),                                // Get or Set a pid paramter
      Limit(EFocLimit, bool),                         // Get or Set a foc limit
      MotionControl(EFocMode, bool),                  // Get or set the mode for the motion controller
      CurrentControl(ECurrentMode, bool),             // Get or set the mode for the current controller
      Monitor(EFocMonitor, bool),                     // Set the monitor status
      EnableStatus(bool, bool), // Get or set the enable status, first bool is enable status, second bool the setter
      SensorOffset(I16F16, bool), // get or set the sensor offset, in range -TAU ..TAU
      Target(I16F16, Option<I16F16>, Option<I16F16>), // target speed, angle or torque with optional torque limit and optional velocity limit
      NrPoles(u8), // idle mode: set the nr of poles. Note: a calibration is needed after changing the number of poles
      Modulation(EModulation),
      ErrorCount, // show the error count on the rtt channel, and reset to zero
    }
  } // end of compile time switch
}

#[derive(Clone, Debug, PartialEq)]
pub enum EFocSimpleError {
  Uninitialized,
  NoMagWarning,
  DataError,
  SerialError,
  AngleSensorError,
  MotorNrError,
  NoMotorMovement,
  NoAngleSensor,
  NoCurrentSensor,
  NotImplementedYet,
  NoData,
  SerialParseError,
  Error,
}

pub type Result<T> = core::result::Result<T, EFocSimpleError>;
