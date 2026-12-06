#![no_std]
#![allow(dead_code)]
pub use crate::cdnet::CdnetPacket;
pub use crate::tools::shaft_position::ShaftPosition;
use fixed::types::I16F16;
use heapless::Vec;

//pub use crate::tools::foc_command_line::FocCommandLine;
pub mod cdnet;
pub mod foc;
pub mod tools;

pub const CD_MESSAGE_LEN: usize = 32;
pub const CD_PACKET_LEN: usize = 37;
pub const SERIAL_QUEUE_LEN: usize = 50; // serial rcx bytes
pub const EVENT_QUEUE_LEN: usize = 10; // events to the user interface
pub const COMMAND_QUEUE_LEN: usize = 10; // commands from the user interface
pub const COMMAND_QUEUE_NR: usize = 2; // channel 0 for application, 1 for motor 1 2 for motor 2 etc

#[derive(Clone, Debug)]
pub enum EFocMonitor {
  DownSample(u32), // down sample. 0 is off
  Set([bool; 7]),  // enable /disable the 7 7 monitored variablen
  Get(I16F16),     // request to return a monitor value
  Sample(Vec<I16F16, 7>),
}

pub type EFocCommand = CdnetPacket;
pub type EFocEvent = [u8; CD_PACKET_LEN];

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
  VescParseError,
  VescCrcError,
  Error,
}
pub type Result<T> = core::result::Result<T, EFocSimpleError>;

/// The trait for getting the shaft angle of the motor from some sensor
pub trait SensorAngle {
  /// Retrieve the angle from the sensor, in a synchrounous way
  /// Return on success the raw angle from the sensor, in radians from 0 .. 2 pi
  fn get_angle(&mut self) -> Result<I16F16>;
}

pub type MessageRx = [u8; 64];
pub struct MessageTx {
  pub data: [u8; 64],
  pub len: usize,
}
