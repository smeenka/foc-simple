use foc_simple::foc::PwmDriver;
use foc_simple::Result;
use snr8503x_hal::motor::{Motor, MotorEvent};

pub struct PwmDriverImpl {
  motor: Motor,
}

impl PwmDriverImpl {
  pub fn new(motor: Motor) -> Self {
    PwmDriverImpl { motor }
  }
  pub fn get_max_duty(&self) -> u16 {
    return self.motor.timer0_reload() as u16;
  }
  pub fn unpend(&self, event: MotorEvent) {
    self.motor.unpend0(event)
  }
}

impl PwmDriver for PwmDriverImpl {
  fn set_pwm(&mut self, phases: [u16; 3]) -> Result<()> {
    self.motor.set_pwm(phases);
    Ok(())
  }
  fn set_enabled(&mut self, enabled: bool) {
    self.motor.motor_oe(enabled);
  }
}
