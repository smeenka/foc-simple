pub mod pwm_driver;
use stm32f1xx_hal::pac::UART4;
use stm32f1xx_hal::serial::Tx;

use as5600::As5600;
use fixed::types::I16F16;
use foc_simple::{EFocSimpleError, FocSerialTx, Result};
use stm32f1::Periph;
use stm32f1xx_hal::i2c::I2c;
use stm32f1xx_hal::pac::i2c1::RegisterBlock;

pub struct SerialTxImpl {
  tx: Tx<UART4>,
}

impl SerialTxImpl {
  pub fn new(tx: Tx<UART4>) -> Self {
    SerialTxImpl { tx }
  }
}

impl FocSerialTx for SerialTxImpl {
  fn send(&mut self, buffer: &[u8]) -> Result<()> {
    match self.tx.bwrite_all_u8(&buffer) {
      Ok(()) => Ok(()),
      Err(_e) => Err(EFocSimpleError::SerialError),
    }
  }
}

pub struct SensorAngleLeft {
  sensor: As5600<I2c<Periph<RegisterBlock, 1073764352>>>,
}

impl SensorAngleLeft {
  pub fn new(i2c: I2c<Periph<RegisterBlock, 1073764352>>) -> Self {
    let sensor = As5600::new(i2c);
    SensorAngleLeft { sensor }
  }
  pub fn get_angle(&mut self) -> Result<I16F16> {
    match self.sensor.angle() {
      Err(_) => Err(EFocSimpleError::AngleSensorError),
      Ok(a) => {
        let angle = ((a as i32) * I16F16::TAU) / 4096;
        Ok(angle)
      }
    }
  }
}

pub struct SensorAngleRight {
  sensor: As5600<I2c<Periph<RegisterBlock, 1073763328>>>,
}

impl SensorAngleRight {
  pub fn new(i2c: I2c<Periph<RegisterBlock, 1073763328>>) -> Self {
    let sensor = As5600::new(i2c);
    SensorAngleRight { sensor }
  }
  pub fn get_angle(&mut self) -> Result<I16F16> {
    match self.sensor.angle() {
      Err(_) => Err(EFocSimpleError::AngleSensorError),
      Ok(a) => {
        let angle = ((a as i32) * I16F16::TAU) / 4096;
        Ok(angle)
      }
    }
  }
}
