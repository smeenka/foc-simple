pub mod pwm_driver;

use snr8503x_hal::serial::SerialTx;
use foc_simple::{FocSerialTx, Result};

pub struct SerialTxImpl {
    serial_tx: SerialTx
}

impl SerialTxImpl {
    pub fn new(serial_tx: SerialTx) -> Self {
       SerialTxImpl { serial_tx} 
    }
}

impl FocSerialTx for SerialTxImpl {
    fn send(&mut self, buffer: &[u8]) -> Result<()> {
        for b in buffer {
            _ = self.serial_tx.write_u8(*b);
            cortex_m::asm::delay(48); // 1 us extra stop time, to be able to deal with the nox exact baudrate
        }
        Ok(())
    }
}