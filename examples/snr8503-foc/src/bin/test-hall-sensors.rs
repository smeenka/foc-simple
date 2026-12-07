#![deny(unsafe_code)]
#![allow(warnings)]
#![no_main]
#![no_std]

use core::fmt::Write;
use cortex_m_rt::exception;
use defmt::info;
use defmt_rtt as _;
use foc_simple::foc::PwmDriver;
use panic_halt as _;
use rtic::app;
use rtic_monotonics::systick::prelude::*;

systick_monotonic!(Mono, 1000);

#[app(device = snr8503_pac, peripherals = true, dispatchers =[SPI_IRQn, I2C_IRQn])]
mod app {
  use fixed::types::I16F16;
  use foc_simple::foc::foc_simple::FocSimple;
  use foc_simple::foc::FocHallSensor;
  use rtic_monotonics::fugit::{Rate, RateExtU32};
  use snr8503x_hal::gpio::{GpioA, GpioB, Pin, PinMode};
  use snr8503x_hal::hall_sensor::{self, HallConfigBit, HallEvent, HallSensor};
  use snr8503x_hal::serial::{self, Serial, SerialTx};
  use snr8503x_hal::system::{System, SystemDev};
  use snr8503x_hal::watchdog::Watchdog;

  use super::*;

  /* bring dependencies into scope */

  #[shared]
  struct Shared {}

  #[local]
  struct Local {
    led: Pin,
    hall: HallSensor,
    tx0: SerialTx,
    tx1: SerialTx,
  }

  #[init]
  fn init(mut cx: init::Context) -> (Shared, Local) {
    // initialize clocks to 48 mhz
    let system = System::init(cx.device.misc);
    system.switch_on(SystemDev::Uart);
    system.switch_on(SystemDev::Hall);

    // switch off watchdog
    let watchdog = Watchdog::init(cx.device.aon);

    // Initialize the systick interrupt & obtain the token to prove that we did
    Mono::start(cx.core.SYST, 48_000_000);

    let gpioa = GpioA::init(cx.device.gpio0);
    let gpiob = GpioB::init(cx.device.gpio1);

    let led = gpioa.pa0;
    led.pin_mode(PinMode::Output);

    let config = serial::Config::default().baudrate(115200); // clock frequency is 49 mhz 2% too fast
    let mut serial = Serial::init(cx.device.uart0, gpiob.pb7, gpiob.pb6, config);

    let mut tx0 = serial.split_tx();
    let mut tx1 = serial.split_tx();

    writeln!(&mut tx0, "Starting rtic_hall for testing hall sensor\r").unwrap();

    let config = hall_sensor::Config::default().filter_width(1000).filter_7_5(true);
    let mut hall = HallSensor::init(cx.device.hall, gpioa.pa4, gpioa.pa5, gpioa.pa6, config);
    hall.set_config_bit(HallConfigBit::ChangeIe);
    hall.set_config_bit(HallConfigBit::OverflowIe);

    // Schedule the blinking task
    blink_task::spawn().ok();

    (Shared {}, Local { led, hall, tx0, tx1 })
  }

  #[task(local = [led ])]
  async fn blink_task(mut cx: blink_task::Context) {
    let mut instant = Mono::now();
    loop {
      info!("blink!");
      cx.local.led.toggle();
      instant += 1.secs();
      Mono::delay_until(instant).await;
    }
  }

  // interrupt driven hall change
  #[task(binds=HALL_IRQn, local=[tx1, hall],  priority = 2)]
  fn hall_task(mut cx: hall_task::Context) {
    let (change, overflow, sw) = cx.local.hall.is_all_event();
    if change {
      writeln!(
        &mut cx.local.tx1,
        "C:{} t:{}",
        cx.local.hall.read_value(),
        cx.local.hall.read_width()
      );
      cx.local.hall.clear_event(HallEvent::Change);
    }
    if overflow {
      writeln!(&mut cx.local.tx1, "Overlow");
      cx.local.hall.clear_event(HallEvent::Overflow);
    }
    if sw {
      writeln!(
        &mut cx.local.tx1,
        "sw C:{} t:{}",
        cx.local.hall.read_value(),
        cx.local.hall.read_width()
      );
      cx.local.hall.clear_event(HallEvent::Software);
    }
  }

  #[exception]
  #[allow(unsafe_code)]
  unsafe fn DefaultHandler(irqn: i16) {
    panic!("Unhandled exception (IRQn = {})", irqn);
  }
}
