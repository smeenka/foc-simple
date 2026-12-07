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
  use foc_simple::cdnet::CdnetSlaveCommand;
  use foc_simple::foc::foc_pwm::FocPwm;
  use foc_simple::foc::foc_simple::FocSimple;
  use foc_simple::foc::FocHallSensor;
  use foc_simple::{EFocCommand, EFocEvent, COMMAND_QUEUE_LEN, COMMAND_QUEUE_NR, EVENT_QUEUE_LEN, SERIAL_QUEUE_LEN};
  use rtic_monotonics::fugit::{Rate, RateExtU32};

  use foc_simple::CdnetPacket;
  use rtic_sync::{
    channel::{Receiver, Sender},
    make_channel,
  };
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
    tx1: SerialTx,
    timer0: Timer0,
    timer1: Timer1,
    sender_rxb: Sender<'static, u8, SERIAL_QUEUE_LEN>,
    serial: Serial,
    event_sender: EventSender,
    cdnet_command: CdnetSlaveCommand,
    receiver0: Receiver<'static, EFocCommand, COMMAND_QUEUE_LEN>, // "application" queue
    sender_ev: Sender<'static, EFocEvent, EVENT_QUEUE_LEN>,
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

    let gpioa = GpioA::init(cx.device.gpio0);
    let gpiob = GpioB::init(cx.device.gpio1);

    let led = gpioa.pa0;
    led.pin_mode(PinMode::Output);

    let config = serial::Config::default().baudrate(114700);
    let mut serial = Serial::init(cx.device.uart0, gpiob.pb7, gpiob.pb6, config);

    serial.listen(Event::RxDone);
    let mut tx0 = serial.split_tx();
    let tx1 = serial.split_tx();

    writeln!(&mut tx0, "T\r").unwrap();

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
    motor.listen0(MotorEvent::T0);

    let max = motor.timer0_reload() as u16;
    let pwm_driver = PwmDriverImpl::new(motor);
    let foc_pwm = FocPwm::new(pwm_driver, max, 1.0);

    let (sender_rxb, receiver_rxb) = make_channel!(u8, SERIAL_QUEUE_LEN);

    let (sender0, receiver0) = make_channel!(EFocCommand, COMMAND_QUEUE_LEN);
    let (sender1, receiver1) = make_channel!(EFocCommand, COMMAND_QUEUE_LEN);
    let command_queues = [sender0, sender1];

    let (sender_ev, receiver_ev) = make_channel!(EFocEvent, EVENT_QUEUE_LEN);

    let cdnet_command = CdnetSlaveCommand::new(receiver_rxb, command_queues);
    let event_sender = EventSender::new(tx0, 0x20, receiver_ev);

    let mut foc_simple = FocSimple::new(receiver1, sender_ev.clone(), foc_pwm);
    foc_simple.set_nr_poles(4);

    // Schedule the blinking task
    blink_task::spawn().ok();
    cdnet_event_task::spawn().ok();
    cdnet_command_task::spawn().ok();
    receiver0_task::spawn().ok();
    (
      Shared { foc_simple },
      Local {
        led,
        tx1,
        timer0,
        timer1,
        sender_rxb,
        serial,
        event_sender,
        cdnet_command,
        hall,
        sender_ev,
        receiver0,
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

  #[task(local = [event_sender], priority = 0)]
  async fn cdnet_event_task(context: cdnet_event_task::Context) {
    info!("Cdnet event task started");
    context.local.event_sender.task().await;
    info!("Cdnet slave event finished");
  }

  #[task(local = [cdnet_command], priority = 2)]
  async fn cdnet_command_task(context: cdnet_command_task::Context) {
    info!("Cdnet command task started");
    context.local.cdnet_command.task().await;
  }

  #[task(local = [receiver0, sender_ev], priority = 0)]
  async fn receiver0_task(cx: receiver0_task::Context) {
    info!("Receiver0` task started");
    let mut data0 = 0;
    loop {
      if let Ok(mut packet) = cx.local.receiver0.recv().await {
        info!("Application got command packet");
        match packet.function() {
          1 => {
            info!("Return info packet to host ");
            let mut result = packet.take_packet();
            CdnetPacket::add_message(&mut result, "BLCD Motor controller");
            _ = cx.local.sender_ev.try_send(result).ok()
          }
          5 => {
            info!("Receiver motor 1.Got: command:{:?}", packet.function());
            let mut nr_send = 0;
            while nr_send < packet.reg_len() {
              CdnetPacket::add_i32(&mut packet, data0);
              data0 += 1;
              nr_send += 4;
            }
            _ = cx.local.sender_ev.try_send(packet.take_packet()).ok()
          }
          _ => (),
        };
      }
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
  #[task(binds=TIMER1_IRQn, local=[timer1], shared=[foc_simple], priority = 3)]
  fn timer1_task(mut cx: timer1_task::Context) {
    cx.shared.foc_simple.lock(|foc| {
      foc.update_100hz();
      foc.handle_command_queue();
    });
    cx.local.timer1.unpend_all();
  }
  // interrupt driven receive task for serial
  #[task(binds=UART_IRQn, local=[sender_rxb, serial],  priority = 3)]
  fn uart_task(mut cx: uart_task::Context) {
    match cx.local.serial.read_u8() {
      Ok(a) => {
        cx.local.sender_rxb.try_send(a);
      }
      Err(_) => (),
    }
  }
  // interrupt driven hall change
  #[task(binds=HALL_IRQn, local=[tx1, hall], shared=[foc_simple], priority = 3)]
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
      //writeln!(&mut cx.local.tx1, "Overlow");
      cx.local.hall.clear_event(HallEvent::Overflow);
    }
    if sw {
      //writeln!(&mut cx.local.tx1, "C:{} t:{}", cx.local.hall.read_value(), cx.local.hall.read_width());
      cx.local.hall.clear_event(HallEvent::Software);
    }
  }

  #[exception]
  #[allow(unsafe_code)]
  unsafe fn DefaultHandler(irqn: i16) {
    panic!("Unhandled exception (IRQn = {})", irqn);
  }
}
