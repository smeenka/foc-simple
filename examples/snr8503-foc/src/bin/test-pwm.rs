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

#[app(device = snr8503_pac, peripherals = true, dispatchers =[SPI_IRQn])]
mod app {
  use super::*;
  use fixed::types::I16F16;
  use foc_simple::foc::{foc_pwm::FocPwm, EModulation};
  use rtic_monotonics::fugit::{Rate, RateExtU32};
  use snr8503_foc::foc_impl::pwm_driver::PwmDriverImpl;
  use snr8503x_hal::gpio::{GpioA, GpioB, Pin, PinMode};
  use snr8503x_hal::motor::{self, Config, Motor, MotorEvent};
  use snr8503x_hal::serial::Event;
  use snr8503x_hal::serial::{self, Serial, SerialTx};
  use snr8503x_hal::system::{System, SystemDev};
  use snr8503x_hal::timer::{self, Timer1, TimerEvent};
  use snr8503x_hal::watchdog::Watchdog;

  #[shared]
  struct Shared {
    foc_pwm: FocPwm<PwmDriverImpl>,
  }
  #[local]
  struct Local {
    led: Pin,
    angle: I16F16,
    timer1: Timer1,
    count0: u32,
    count1: u32,
    count2: u32,
    tx0: SerialTx,
    tx1: SerialTx,
    tx2: SerialTx,
  }

  #[init]
  fn init(mut cx: init::Context) -> (Shared, Local) {
    // initialize clocks to 48 mhz
    let system = System::init(cx.device.misc);
    system.switch_on(SystemDev::Uart);
    system.switch_on(SystemDev::Timer1);
    system.switch_on(SystemDev::McPwm);

    // switch off watchdog
    let watchdog = Watchdog::init(cx.device.aon);

    // Initialize the systick interrupt & obtain the token to prove that we did
    Mono::start(cx.core.SYST, 48_000_000);

    let gpioa = GpioA::init(cx.device.gpio0);
    let gpiob = GpioB::init(cx.device.gpio1);

    let led = gpioa.pa0;
    led.pin_mode(PinMode::Output);

    let config = serial::Config::default().baudrate(114700); // clock frequency is 49 mhz 2% too fast
    let mut serial = Serial::init(cx.device.uart0, gpiob.pb7, gpiob.pb6, config);

    let mut tx0 = serial.split_tx();
    let mut tx1 = serial.split_tx();
    let mut tx2 = serial.split_tx();

    writeln!(&mut tx0, "Starting rtic_timer01\r").unwrap();

    let config = motor::Config::default()
      .khz_24()
      .pins6(gpioa.pa10, gpioa.pa11, gpioa.pa12, gpioa.pa13, gpioa.pa14, gpioa.pa15);
    let motor = Motor::init(cx.device.mcpwm, config);

    let max = motor.timer0_reload() as u16;
    let mut pwm_driver = PwmDriverImpl::new(motor);
    pwm_driver.set_enabled(true);
    let foc_pwm = FocPwm::new(pwm_driver, max, 0.4);

    let config = timer::Config::default().khz_5();
    let timer1 = Timer1::init(cx.device.timer1, config);
    timer1.listen(TimerEvent::OverZero);

    // Schedule the blinking task
    blink_task::spawn().ok();
    motor_task::spawn().ok();
    (
      Shared { foc_pwm },
      Local {
        led,
        tx0,
        tx1,
        tx2,
        count0: 0,
        count1: 0,
        count2: 0,
        angle: I16F16::ZERO,
        timer1,
      },
    )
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

  #[task(local=[tx0], shared=[foc_pwm])]
  async fn motor_task(mut cx: motor_task::Context) {
    writeln!(
      &mut cx.local.tx0,
      "motor  with sinusoidal driver, 1/4 torque, one turn per second"
    );
    loop {
      // 2. Run the FOC algorithm
      //cx.local.foc_pwm.update(curr_angle, I16F16::ONE, None).unwrap();
      Mono::delay(5.secs()).await;
      writeln!(&mut cx.local.tx0, "Disable motor");
      cx.shared.foc_pwm.lock(|pwm| {
        pwm.set_enabled(false);
      });
      Mono::delay(5.secs()).await;
      writeln!(&mut cx.local.tx0, "Enable motor");
      cx.shared.foc_pwm.lock(|pwm| {
        pwm.set_enabled(true);
      });
    }
  }

  // ticker task generating signals with 25 Khrz
  #[task(binds=TIMER1_IRQn, local=[tx1, timer1, angle, count1], shared=[foc_pwm], priority = 4)]
  fn timer_task(mut cx: timer_task::Context) {
    let mut ang = *cx.local.angle;
    ang += I16F16::TAU / 1000;
    if ang >= I16F16::TAU {
      ang -= I16F16::TAU;
    }
    *cx.local.angle = ang;

    let (sin_angle, cos_angle) = cordic::sin_cos(ang);

    // 2. Run the FOC algorithm
    cx.shared.foc_pwm.lock(|pwm| {
      pwm.update_pwm(sin_angle, cos_angle, I16F16::ONE / 4, I16F16::ZERO);
    });

    *cx.local.count1 += 1;
    if *cx.local.count1 >= 5000 {
      *cx.local.count1 = 0;
      writeln!(&mut cx.local.tx1, "Timer 1 tick\r").unwrap();
    }
    cx.local.timer1.unpend_all();
  }

  #[exception]
  #[allow(unsafe_code)]
  unsafe fn DefaultHandler(irqn: i16) {
    panic!("Unhandled exception (IRQn = {})", irqn);
  }
}
