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
  use foc_simple::foc::ECurrentMode;
  use foc_simple::foc::EFocMode;
  use foc_simple::foc::{foc_pwm::FocPwm, EModulation, FocHallSensor};
  use foc_simple::{EFocCommand, EFocEvent, COMMAND_QUEUE_LEN, EVENT_QUEUE_LEN};
  use rtic_monotonics::fugit::{Instant, Rate, RateExtU32};
  use rtic_sync::{channel::*, make_channel};
  use snr8503_foc::foc_impl::event_sender::EventSender;
  use snr8503_foc::foc_impl::pwm_driver::PwmDriverImpl;
  use snr8503x_hal::adc::{self, Adc, AnalogSrc, RegisterBits, TriggerMode};
  use snr8503x_hal::gpio::{GpioA, GpioB, Pin, PinMode, PullMode};
  use snr8503x_hal::hall_sensor::{self, HallConfigBit, HallEvent, HallSensor};
  use snr8503x_hal::motor::{self, Config, Motor, MotorEvent};
  use snr8503x_hal::serial::{self, Event, Serial, SerialTx};
  use snr8503x_hal::system::{System, SystemDev};
  use snr8503x_hal::timer::{self, Timer0, Timer1, TimerEvent};
  use snr8503x_hal::watchdog::Watchdog;

  #[shared]
  struct Shared {
    foc_simple: FocSimple<PwmDriverImpl>,
    target: I16F16,
    blink: u8,
  }

  #[local]
  struct Local {
    led: Pin,
    cw_ccw: Pin,
    m_input: Pin,
    hall: HallSensor,
    tx0: SerialTx,
    tx1: SerialTx,
    timer0: Timer0,
    timer1: Timer1,
    adc: Adc,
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
    system.switch_on_adc();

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
    let tx1 = serial.split_tx();

    let cw_ccw = gpioa.pa9;
    cw_ccw.pull_mode(PullMode::PullUp);
    cw_ccw.pin_mode(PinMode::Input);

    let m_input = gpiob.pb3;
    m_input.pull_mode(PullMode::PullUp); // This input does NOT have a pullup resistor. Connect with 10K to +5 volt!
    m_input.pin_mode(PinMode::Input);

    writeln!(&mut tx0, "Demo application\r").unwrap();

    let config = hall_sensor::Config::default().filter_width(1000).filter_7_5(true);
    let mut hall = HallSensor::init(cx.device.hall, gpioa.pa4, gpioa.pa5, gpioa.pa6, config);
    hall.set_config_bit(HallConfigBit::ChangeIe);
    hall.set_config_bit(HallConfigBit::OverflowIe);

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
    let foc_pwm = FocPwm::new(pwm_driver, max, 0.8);

    let (_, receiver1) = make_channel!(EFocCommand, COMMAND_QUEUE_LEN);
    let (sender_ev, _) = make_channel!(EFocEvent, EVENT_QUEUE_LEN);

    let mut foc_simple = FocSimple::new(receiver1, sender_ev, foc_pwm);
    foc_simple.set_nr_poles(4);

    let adc = Adc::init(cx.device.adc, adc::Config::default());
    adc.set_trigger_utimer(true); // select utimer as trimmger src
    adc.set_trigger_mode(TriggerMode::OneRound);
    adc.set_trigger_enable(true, false, false, false); // trigger on utimer0 channel 0
    adc.set_sampling_times(RegisterBits::Bits0123, 3);
    adc.set_sampling_source(0, AnalogSrc::Temp);
    adc.set_sampling_source(1, AnalogSrc::Ch4); // voltage supply
    adc.set_sampling_source(2, AnalogSrc::Ch5); // potmeter

    // Schedule the blinking task
    blink_task::spawn().ok();
    motor_task::spawn().ok();
    adc_task::spawn().ok();
    (
      Shared {
        foc_simple,
        target: I16F16::ZERO,
        blink: 1,
      },
      Local {
        led,
        cw_ccw,
        m_input,
        tx0,
        tx1,
        timer0,
        timer1,
        hall,
        adc,
      },
    )
  }

  #[task(local = [led ], shared=[blink])]
  async fn blink_task(mut cx: blink_task::Context) {
    let mut instant = Mono::now();
    let mut blink_count = 1;
    loop {
      info!("blink!");
      cx.shared.blink.lock(|b| {
        blink_count = *b;
      });
      cx.local.led.set_high();
      for i in 0..blink_count {
        cx.local.led.toggle();
        Mono::delay(100.millis()).await;
        cx.local.led.toggle();
        Mono::delay(100.millis()).await;
      }
      instant += 2.secs();
      Mono::delay_until(instant).await;
    }
  }
  #[task(local = [adc, tx0, cw_ccw], shared = [target])]
  async fn adc_task(mut cx: adc_task::Context) {
    let mut count = 0;
    let mut instant = Mono::now();
    loop {
      instant += 100.millis();
      count += 1;
      let temp = cx.local.adc.read(0);
      let volt = cx.local.adc.read(1);
      let potm = cx.local.adc.read(2);
      let mut target = potm as i16;
      if cx.local.cw_ccw.is_low() {
        target *= -1;
      };
      cx.shared.target.lock(|t| {
        *t = I16F16::from_num(target);
      });

      if count % 10 == 0 {
        writeln!(
          &mut cx.local.tx0,
          "temp:{}\t volt:{} \t potm: {} \r",
          temp, volt, target
        )
        .unwrap();
      }
      Mono::delay_until(instant).await;
    }
  }

  // motor task, waiting for incoming signals for 1 ms, 10 ms, hall sensor and commands
  #[task(local=[tx1, m_input], shared=[foc_simple, target, blink], priority = 2)]
  async fn motor_task(mut cx: motor_task::Context) {
    let mut mode = EFocMode::Velocity(false);
    let mut target = I16F16::ZERO;
    let mut m_input_filter: u8 = 0;
    let mut idle = true;
    cx.shared.foc_simple.lock(|foc| {
      foc.set_enabled(true);
      foc.set_foc_mode(EFocMode::Calibration(None));
    });
    writeln!(&mut cx.local.tx1, "Calibration in progress");
    Mono::delay_until(Mono::now() + 5.secs()).await;

    info!("Calibration finished");
    cx.shared.foc_simple.lock(|foc| {
      foc.set_foc_mode(EFocMode::Velocity(false));
      foc.set_velocity_limit(I16F16::TAU * 50);
      foc.set_back_emf_factor(I16F16::ONE * 4);
      foc.set_current_mode(ECurrentMode::BackEmfModel);
    });
    loop {
      cx.shared.target.lock(|t| {
        let abs = t.abs();
        idle = abs < 20;
        target = *t;
      });
      if idle {
        m_input_filter = m_input_filter << 1;
        if cx.local.m_input.is_high() {
          m_input_filter |= 1;
        };
        if (m_input_filter & 0xF) == 0b0111 {
          let mut blink = 1;
          (mode, blink) = match &mode {
            EFocMode::Velocity(false) => (EFocMode::Angle(false), 2),
            EFocMode::Angle(_) => (EFocMode::Torque, 3),
            EFocMode::Torque => (EFocMode::Velocity(false), 1),
            _ => (EFocMode::Velocity(false), 1),
          };
          cx.shared.blink.lock(|b| {
            *b = blink;
          });
          cx.shared.foc_simple.lock(|foc| {
            foc.set_foc_mode(mode.clone());
          });
        }
      } else {
        let input01 = target / 4096;
        let tgt = match &mode {
          EFocMode::Velocity(_) => 50 * input01,
          EFocMode::Angle(_) => I16F16::TAU * input01,
          EFocMode::Torque => input01,
          _ => I16F16::ZERO,
        };
        cx.shared.foc_simple.lock(|foc| {
          foc.set_target(tgt);
        });
      }
      Mono::delay(100.millis()).await;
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
      cx.local.hall.clear_event(HallEvent::Overflow);
    }
    if sw {
      cx.local.hall.clear_event(HallEvent::Software);
    }
  }

  #[exception]
  #[allow(unsafe_code)]
  unsafe fn DefaultHandler(irqn: i16) {
    panic!("Unhandled exception (IRQn = {})", irqn);
  }
}
