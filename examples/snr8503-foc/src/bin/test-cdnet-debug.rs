#![allow(unsafe_code)]
#![allow(warnings)]
#![no_main]
#![no_std]

use core::fmt::Write;
use cortex_m_rt::exception;
use defmt::info;
use defmt_rtt as _;
use panic_halt as _;
use rtic::app;
use rtic_monotonics::systick::prelude::*;
use snr8503_pac;
systick_monotonic!(Mono, 1000);

#[app(device = snr8503_pac, peripherals = true, dispatchers =[SPI_IRQn, I2C_IRQn])]
mod app {
  use super::*;
  use fixed::types::I16F16;
  use foc_simple::cdnet::{CdnetPacket, CdnetSlaveCommand};
  use foc_simple::{FocCommand, FocEvent, COMMAND_QUEUE_LEN, COMMAND_QUEUE_NR, EVENT_QUEUE_LEN, SERIAL_QUEUE_LEN};
  use foc_simple::FocEventSender;
  use rtic_monotonics::fugit::{Rate, RateExtU32};
  use rtic_sync::{channel::*, make_channel};
  use snr8503_foc::foc_impl::SerialTxImpl;
  use snr8503_pac::hall;
  use snr8503x_hal::gpio::{GpioA, GpioB, Pin, PinMode};
  use snr8503x_hal::hall_sensor::HallEvent;
  use snr8503x_hal::hall_sensor::{self, HallConfigBit, HallSensor};
  use snr8503x_hal::serial::{self, Event, Serial, SerialTx, StopBits};
  use snr8503x_hal::system::{System, SystemDev};
  use snr8503x_hal::watchdog::Watchdog;

  #[shared]
  struct Shared {}

  #[local]
  struct Local {
    led: Pin,
    serial: Serial,
    foc_event_sender: FocEventSender<SerialTxImpl>,
    cdnet_command: CdnetSlaveCommand,
    application_recv: Receiver<'static, FocCommand, COMMAND_QUEUE_LEN>,
    motor1_recv: Receiver<'static, FocCommand, COMMAND_QUEUE_LEN>,
    event00: Sender<'static, FocEvent, EVENT_QUEUE_LEN>,
    event01: Sender<'static, FocEvent, EVENT_QUEUE_LEN>,
    event02: Sender<'static, FocEvent, EVENT_QUEUE_LEN>,
    event1: Sender<'static, FocEvent, EVENT_QUEUE_LEN>,
    byte_sender: Sender<'static, u8, SERIAL_QUEUE_LEN>,
  }

  #[init]
  fn init(mut cx: init::Context) -> (Shared, Local) {
    let system = System::init(cx.device.misc);
    system.switch_on(SystemDev::Uart);
    system.switch_on(SystemDev::Hall);

    // switch off watchdog
    let watchdog = Watchdog::init(cx.device.aon);

    // Initialize Mono interrupt & clocks
    Mono::start(cx.core.SYST, 48_000_000);

    let gpioa = GpioA::init(cx.device.gpio0);
    let gpiob = GpioB::init(cx.device.gpio1);

    let led = gpioa.pa0;
    led.pin_mode(PinMode::Output);

    let config = serial::Config::default().baudrate(115200);
    let mut serial = Serial::init(cx.device.uart0, gpiob.pb7, gpiob.pb6, config);

    // Configure P0.0 as Output, reset is not available anymore
    serial.listen(Event::RxDone);
    let mut tx0 = serial.split_tx();
    let tx2 = serial.split_tx();

    writeln!(&mut tx0, "Starting tewst-cdnet-debug\r").unwrap();

    let (byte_sender, byte_recv) = make_channel!(u8, SERIAL_QUEUE_LEN);
    let (application_sender, application_recv) = make_channel!(FocCommand, COMMAND_QUEUE_LEN);
    let (motor1_sender, motor1_recv) = make_channel!(FocCommand, COMMAND_QUEUE_LEN);
    let (event_sender, event_recv) = make_channel!(FocEvent, EVENT_QUEUE_LEN);

    let command_queues = [application_sender, motor1_sender];
    let cdnet_command = CdnetSlaveCommand::new(byte_recv, command_queues);

    let serial_tx_impl = SerialTxImpl::new(tx2);
    let foc_event_sender = FocEventSender::new(serial_tx_impl, event_recv);

    // Schedule the blinking task
    blink_task::spawn().ok();
    cdnet_event_task::spawn().ok();
    cdnet_command_task::spawn().ok();
    debug_send_task::spawn().ok();
    receiver0_task::spawn().ok();
    receiver1_task::spawn().ok();
    graph_send_task::spawn().ok();
    (
      Shared {},
      Local {
        led,
        serial,
        byte_sender,
        foc_event_sender,
        cdnet_command,
        application_recv,
        motor1_recv,
        event00: event_sender.clone(),
        event01: event_sender.clone(),
        event02: event_sender.clone(),
        event1: event_sender,
      },
    )
  }
  #[task(local = [led ], priority = 1)]
  async fn blink_task(mut cx: blink_task::Context) {
    let mut instant = Mono::now();
    loop {
      info!("blink!");
      cx.local.led.toggle();
      instant += 1.secs();
      Mono::delay_until(instant).await;
    }
  }

  #[task(local = [foc_event_sender], priority = 1)]
  async fn cdnet_event_task(context: cdnet_event_task::Context) {
    info!("Cdnet event task started");
    context.local.foc_event_sender.task().await;
    info!("Cdnet slave event finished");
  }
  #[task(local = [cdnet_command], priority = 1)]
  async fn cdnet_command_task(context: cdnet_command_task::Context) {
    info!("Cdnet command task started");
    context.local.cdnet_command.task().await;
    info!("Cdnet slave event finished");
  }

  #[task(local = [event00], priority = 1)]
  async fn debug_send_task(cx: debug_send_task::Context) {
    loop {
      Mono::delay(10.secs()).await;
      cx.local
        .event00
        .send(CdnetPacket::debug_packet(0x20, "Message 1 send now "))
        .await;
      Mono::delay(10.millis()).await;
      cx.local
        .event00
        .send(CdnetPacket::debug_packet(0x20, "Message 2 send now "))
        .await;
      Mono::delay(10.millis()).await;
      cx.local
        .event00
        .send(CdnetPacket::debug_packet(0x20, "Message 3 send now "))
        .await;
      Mono::delay(10.millis()).await;
      cx.local
        .event00
        .send(CdnetPacket::debug_packet(0x20, "Message 4 send now "))
        .await;
    }
  }

  #[task(local = [event02], priority = 2)]
  async fn graph_send_task(cx: graph_send_task::Context) {
    let mut time = 0;
    let mut data = I16F16::ONE * 90;
    let mut sign = I16F16::ONE;
    loop {
      let mut packet = CdnetPacket::graph_packet(0x20, 0, time);
      CdnetPacket::add_i16(&mut packet, (data * 1000).to_num());
      let mut packet1 = CdnetPacket::graph_packet(0x20, 1, time);
      CdnetPacket::add_i16(&mut packet1, data.to_num());
      CdnetPacket::add_i32(&mut packet1, (data * 1000).to_num());
      if data > 500 {
        sign = I16F16::NEG_ONE;
      }
      if data < -500 {
        sign = I16F16::ONE;
      }
      data += sign;
      time += 1;
      cx.local.event02.send(packet.take_packet()).await;
      cx.local.event02.send(packet1.take_packet()).await;
      Mono::delay(100.millis()).await;
    }
  }

  #[task(local = [application_recv, event01 ], priority = 1)]
  async fn receiver0_task(mut cx: receiver0_task::Context) {
    info!("Receiver0` task started");
    let mut data0 = 1;
    loop {
      if let Ok(mut packet) = cx.local.application_recv.recv().await {
        info!("Receiver for motor0. got command packet");
        match packet.function() {
          1 => {
            info!("Return info packet to host ");
            let mut result = packet.take_packet();
            CdnetPacket::add_message(&mut result, "Cdnet Test Device");
            _ = cx.local.event01.try_send(result).ok()
          }
          5 => {
            info!("Receiver motor 1.Got: command:{:?}", packet.function());
            let mut nr_send = 0;
            while nr_send < packet.reg_len() {
              packet.add_i32(data0);
              data0 += 1;
              nr_send += 4;
            }
            _ = cx.local.event01.try_send(packet.take_packet()).ok()
          }
          _ => (),
        };
      }
    }
    info!("Receiver0 task finished");
  }
  #[task(local = [motor1_recv, event1], priority = 1)]
  async fn receiver1_task(mut cx: receiver1_task::Context) {
    info!("Receiver1 task started");
    let mut data1 = 0x101;
    loop {
      if let Ok(mut packet) = cx.local.motor1_recv.recv().await {
        info!("Receiver motor 1.Got: command:{:?}", packet.function());
        let mut nr_send = 0;
        while nr_send < packet.reg_len() {
          packet.add_i32(data1);
          data1 += 1;
          nr_send += 4;
        }
        _ = cx.local.event1.try_send(packet.take_packet()).ok()
      }
    }
    info!("Receiver1 task finished");
  }

  // interrupt driven receive task for serial
  #[task(binds=UART_IRQn, local=[byte_sender, serial],  priority = 2)]
  fn uart_task(mut cx: uart_task::Context) {
    match cx.local.serial.read_u8() {
      Ok(a) => {
        cx.local.byte_sender.try_send(a);
      }
      Err(_) => (),
    }
  }

  #[exception]
  #[allow(unsafe_code)]
  unsafe fn DefaultHandler(irqn: i16) {
    panic!("Unhandled exception (IRQn = {})", irqn);
  }
}
