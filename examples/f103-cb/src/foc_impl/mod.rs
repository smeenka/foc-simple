pub mod pwm_driver;

use foc_simple::{EFocSimpleError, FocSerialTx, Result};
use stm32f1xx_hal::pac::USART2;
use stm32f1xx_hal::serial::Tx;

pub struct SerialTxImpl {
  tx: Tx<USART2>,
}

impl SerialTxImpl {
  pub fn new(tx: Tx<USART2>) -> Self {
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

