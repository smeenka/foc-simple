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
  use super::*;
  use fixed::types::I16F16;
  use foc_simple::foc::foc_simple::FocSimple;
  use foc_simple::foc::EFocMode;
  use foc_simple::foc::{foc_pwm::FocPwm, EModulation, FocHallSensor};
  use foc_simple::{EFocCommand, EFocEvent, COMMAND_QUEUE_LEN, EVENT_QUEUE_LEN};
  use rtic_monotonics::fugit::{Instant, Rate, RateExtU32};
  use rtic_sync::{channel::*, make_channel};
  use snr8503_foc::foc_impl::event_sender::EventSender;
  use snr8503_foc::foc_impl::pwm_driver::PwmDriverImpl;
  use snr8503x_hal::gpio::{GpioA, GpioB, Pin, PinMode};
  use snr8503x_hal::hall_sensor::{self, HallConfigBit, HallEvent, HallSensor};
  use snr8503x_hal::motor::{self, Config, Motor, MotorEvent};
  use snr8503x_hal::serial::{self, Event, Serial, SerialTx};
  use snr8503x_hal::system::{System, SystemDev};
  use snr8503x_hal::timer::{self, Timer0, Timer1, TimerEvent};
  use snr8503x_hal::watchdog::Watchdog;

  #[shared]
  struct Shared {
    foc_simple: FocSimple<PwmDriverImpl>,
  }

  #[local]
  struct Local {
    led: Pin,
    hall: HallSensor,
    tx0: SerialTx,
    tx1: SerialTx,
    timer0: Timer0,
    timer1: Timer1,
    receiver_ev: Receiver<'static, EFocEvent, EVENT_QUEUE_LEN>,
  }

  #[init]
  fn init(mut cx: init::Context) -> (Shared, Local) {
    // initialize clocks to 48 mhz
    let system = System::init(cx.device.misc);
    system.switch_on(SystemDev::Uart);
    system.switch_on(SystemDev::Hall);
    system.switch_on(SystemDev::Timer0);
    system.switch_on(SystemDev::Timer1);
    system.switch_on(SystemDev::McPwm);

    // switch off watchdog
    let watchdog = Watchdog::init(cx.device.aon);

    // Initialize the systick interrupt & obtain the token to prove that we did
    Mono::start(cx.core.SYST, 48_000_000);

    // Configure P0.0 as Output, reset is not available anymore
    let gpioa = GpioA::init(cx.device.gpio0);
    let gpiob = GpioB::init(cx.device.gpio1);

    let led = gpioa.pa0;
    led.pin_mode(PinMode::Output);

    let config = serial::Config::default().baudrate(115200);
    let mut serial = Serial::init(cx.device.uart0, gpiob.pb7, gpiob.pb6, config);

    let mut tx0 = serial.split_tx();
    let tx1 = serial.split_tx();

    writeln!(&mut tx0, "Test velocity, closed loop\r").unwrap();

    let config = timer::Config::default().khz_5();
    let timer0 = Timer0::init(cx.device.timer0, config);
    timer0.listen(TimerEvent::OverZero);

    let config = timer::Config::default()
      .clk_div(timer::TimerClkDiv::Div16)
      .threshold(29_999); // 100 hzjjj
    let timer1 = Timer1::init(cx.device.timer1, config);
    timer1.listen(TimerEvent::OverZero);

    let config = motor::Config::default()
      .khz_24()
      .pins6(gpioa.pa10, gpioa.pa11, gpioa.pa12, gpioa.pa13, gpioa.pa14, gpioa.pa15);
    let motor = Motor::init(cx.device.mcpwm, config);

    let max = motor.timer0_reload() as u16;
    let pwm_driver = PwmDriverImpl::new(motor);
    let foc_pwm = FocPwm::new(pwm_driver, max, 0.5);

    let (sender1, receiver1) = make_channel!(EFocCommand, COMMAND_QUEUE_LEN);
    let (sender_ev, receiver_ev) = make_channel!(EFocEvent, EVENT_QUEUE_LEN);

    let mut foc_simple = FocSimple::new(receiver1, sender_ev.clone(), foc_pwm);
    foc_simple.set_nr_poles(4);

    let config = hall_sensor::Config::default().filter_width(1000).filter_7_5(true);
    let mut hall = HallSensor::init(cx.device.hall, gpioa.pa4, gpioa.pa5, gpioa.pa6, config);
    hall.set_config_bit(HallConfigBit::ChangeIe);
    hall.set_config_bit(HallConfigBit::OverflowIe);

    // Schedule the blinking task
    // Schedule the blinking task
    blink_task::spawn().ok();
    motor_task::spawn().ok();
    receiver_task::spawn().ok();
    (
      Shared { foc_simple },
      Local {
        led,
        tx0,
        tx1,
        timer0,
        timer1,
        hall,
        receiver_ev,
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

  #[task(local = [receiver_ev ], priority = 1)]
  async fn receiver_task(mut cx: receiver_task::Context) {
    // consume and drop the messagas in the event receive channel
    loop {
      _ = cx.local.receiver_ev.recv().await;
    }
  }

  // motor task, waiting for incoming signals for 1 ms, 10 ms, hall sensor and commands
  #[task(local=[tx1], shared=[foc_simple], priority = 2)]
  async fn motor_task(mut cx: motor_task::Context) {
    writeln!(
      &mut cx.local.tx1,
      "BLCD motor  with sinusiode driver, 1/4 torque, 1 rad/s"
    );
    cx.shared.foc_simple.lock(|foc| {
      foc.set_enabled(true);
      foc.set_foc_mode(EFocMode::Calibration(None));
    });
    writeln!(&mut cx.local.tx1, "Calibration in progress");
    Mono::delay_until(Mono::now() + 5.secs()).await;

    info!("Calibration finished");
    cx.shared.foc_simple.lock(|foc| {
      foc.set_foc_mode(EFocMode::Velocity(false));
      foc.set_velocity_limit(I16F16::ONE * 10);
    });
    loop {
      writeln!(&mut cx.local.tx1, "Motor 600 RPM");
      cx.shared.foc_simple.lock(|foc| {
        foc.set_target(I16F16::TAU * 10);
      });
      Mono::delay(10.secs()).await;

      writeln!(&mut cx.local.tx1, "Motor stopping");
      cx.shared.foc_simple.lock(|foc| {
        foc.set_target(I16F16::ZERO);
      });
      Mono::delay(3.secs()).await;

      writeln!(&mut cx.local.tx1, "Motor negative 600 RPM");
      cx.shared.foc_simple.lock(|foc| {
        foc.set_target(-10 * I16F16::TAU);
      });
      Mono::delay(10.secs()).await;
    }
  }
  // interrupt driven receive task for timer0
  #[task(binds=TIMER0_IRQn, local=[timer0], shared=[foc_simple], priority = 2)]
  fn timer0_task(mut cx: timer0_task::Context) {
    cx.shared.foc_simple.lock(|foc| {
      match foc.update_foc() {
        Ok(_) => (),
        Err(e) => info!("Error"),
      };
    });
    cx.local.timer0.unpend_all();
  }
  // interrupt driven receive task for timer1
  #[task(binds=TIMER1_IRQn, local=[timer1], shared=[foc_simple], priority = 1)]
  fn timer1_task(mut cx: timer1_task::Context) {
    cx.shared.foc_simple.lock(|foc| {
      foc.update_100hz();
      foc.handle_command_queue();
    });
    cx.local.timer1.unpend_all();
  }

  // interrupt driven hall change
  #[task(binds=HALL_IRQn, local=[hall], shared=[foc_simple], priority = 3)]
  fn hall_task(mut cx: hall_task::Context) {
    let (change, overflow, sw) = cx.local.hall.is_all_event();
    if change {
      let raw_state = cx.local.hall.read_value();
      let state = FocHallSensor::calc_hall_state(raw_state as usize);
      cx.shared.foc_simple.lock(|foc| {
        foc.update_angle_from_hall(state);
      });
      cx.local.hall.clear_event(HallEvent::Change);
    }
    if overflow {
      info!("Overflow");
      cx.local.hall.clear_event(HallEvent::Overflow);
    }
    if sw {
      info!("Sw Event");
      cx.local.hall.clear_event(HallEvent::Software);
    }
  }

  #[exception]
  #[allow(unsafe_code)]
  unsafe fn DefaultHandler(irqn: i16) {
    panic!("Unhandled exception (IRQn = {})", irqn);
  }
}
