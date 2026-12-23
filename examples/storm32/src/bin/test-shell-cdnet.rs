#![deny(unsafe_code)]
#![allow(warnings)]
#![no_main]
#![no_std]

use defmt::info;
use defmt_rtt as _; // wires up RTT as the transport for defmt
use panic_halt as _;
use rtic::app;
use rtic_monotonics::systick::prelude::*;
use stm32f1xx_hal::gpio::Pin;
use stm32f1xx_hal::pac::EXTI;
use stm32f1xx_hal::pac::{TIM1, TIM2, TIM3, TIM4};
use stm32f1xx_hal::timer::pwm_input::PwmInput;
use stm32f1xx_hal::timer::Tim2NoRemap;

systick_monotonic!(Mono, 1_000);

/// this app should be used with feature flag api_cdnet enabled in cargo.toml
#[app(device = stm32f1xx_hal::pac, peripherals = true, dispatchers = [SPI1, SPI2])]
mod app {
  use super::*;
  use fixed::types::I16F16;
  use foc_simple::cdnet::CdnetSlaveCommand;
  use foc_simple::foc::foc_pwm::FocPwm;
  use foc_simple::foc::foc_simple::FocSimple;
  use foc_simple::foc::{EFocMode, EModulation};
  use foc_simple::{
    CdnetPacket, FocCommand, FocEvent, FocEventSender, COMMAND_QUEUE_LEN, EVENT_QUEUE_LEN, SERIAL_QUEUE_LEN,
  };
  use rtic_monotonics::fugit::{Instant, Rate, RateExtU32};
  use rtic_sync::{channel::*, make_channel};
  use stm32f1::Periph;
  use stm32f1xx_hal::gpio::{PA15, PB10, PB12, PB14};
  use stm32f1xx_hal::i2c::I2c;
  use stm32f1xx_hal::i2c::Instance;
  use stm32f1xx_hal::pac::UART4;
  use stm32f1xx_hal::prelude::_stm32f4xx_hal_timer_TimerExt;
  use stm32f1xx_hal::serial::SerialExt;
  use stm32f1xx_hal::serial::{Config, Rx, Serial};
  use stm32f1xx_hal::time::Bps;
  use stm32f1xx_hal::timer::CounterHz;
  use stm32f1xx_hal::timer::Event;
  use stm32f1xx_hal::{
    afio::AfioExt,
    flash::FlashExt,
    gpio::{Edge, ExtiPin, GpioExt, Input, Output, PullUp, PushPull, PA0, PA10, PA2, PA4, PB2, PC13},
    pac::Peripherals,
    rcc::{self, Clocks, RccExt},
    time::KiloHertz,
    timer::pwm_input::{Configuration, ReadMode},
    timer::{Channel, PwmExt, Tim1NoRemap, Tim2NoRemap, Tim3NoRemap, Tim4NoRemap, Timer},
  };
  use storm32::foc_impl::pwm_driver::{LeftDriverImpl, RightDriverImpl};
  use storm32::foc_impl::{SensorAngleLeft, SensorAngleRight, SerialTxImpl};

  #[shared]
  struct Shared {
    foc_l: FocSimple<LeftDriverImpl>,
    //foc_r: FocSimple<RightDriverImpl>,
  }

  #[local]
  struct Local {
    rx: Rx<UART4>,
    led: PB12<Output<PushPull>>,
    sensor_l: SensorAngleLeft,
    //sensor_r: SensorAngleRight,
    timer1: CounterHz<TIM1>,
    timer4: CounterHz<TIM4>,
    counter: usize,
    foc_event_sender: FocEventSender<SerialTxImpl>,
    cdnet_command: CdnetSlaveCommand,
    application_recv: Receiver<'static, FocCommand, COMMAND_QUEUE_LEN>, // "application" queue
    event_sender: Sender<'static, FocEvent, EVENT_QUEUE_LEN>,
    byte_sender: Sender<'static, u8, SERIAL_QUEUE_LEN>,
  }

  #[init]
  fn init(mut cx: init::Context) -> (Shared, Local) {
    // Setup clocks
    let mut flash = cx.device.FLASH.constrain();
    let mut rcc = cx
      .device
      .RCC
      .freeze(rcc::Config::hsi().sysclk(72.MHz()).pclk1(36.MHz()), &mut flash.acr);

    // Initialize Mono interrupt & clocks
    Mono::start(cx.core.SYST, 36_000_000);

    let mut gpioa = cx.device.GPIOA.split(&mut rcc);
    let mut gpiob = cx.device.GPIOB.split(&mut rcc);
    let mut gpioc = cx.device.GPIOC.split(&mut rcc);
    let mut afio = cx.device.AFIO.constrain(&mut rcc);

    let led = gpiob.pb12.into_push_pull_output(&mut gpiob.crh);

    // Instantiate TIM1 that will be used to create the 1 Khz  clock for the inner loop
    let mut timer1 = cx.device.TIM1.counter_hz(&mut rcc);
    timer1.start(1000.Hz()).unwrap();
    // Generate an interrupt when the timer expires
    timer1.listen(Event::Update);

    // Instantiate TIM4 that will be used to create the 5000 hrz clock to read out the analog sensors
    let mut timer4 = cx.device.TIM4.counter_hz(&mut rcc);
    timer4.start(500.Hz()).unwrap();
    // Generate an interrupt when the timer expires
    timer4.listen(Event::Update);

    // disable jtag
    let (pa15, _pb3, _pb4) = afio.mapr.disable_jtag(gpioa.pa15, gpiob.pb3, gpiob.pb4);

    // angle sensors
    // Configure I2C1 for right wheel
    /*
    let scl = gpiob.pb6;
    let sda = gpiob.pb7;
    let mut i2c_r = I2c::new(
      cx.device.I2C1,
      (scl, sda),
      stm32f1xx_hal::i2c::Mode::standard(400.kHz()),
      &mut rcc,
    );
    //type is: I2c<Periph<RegisterBlock, 1073763328>>
    // wrap as5600 object to make the SensorAngle interface available
    let sensor_r = SensorAngleRight::new(i2c_r);
    */
    // Configure I2C2 for left wheel
    let scl = gpiob.pb10;
    let sda = gpiob.pb11;
    let mut i2c_l = I2c::new(
      cx.device.I2C2,
      (scl, sda),
      stm32f1xx_hal::i2c::Mode::standard(400.kHz()),
      &mut rcc,
    );
    // wrap as5600 object to make the SensorAngle interface available
    let sensor_l = SensorAngleLeft::new(i2c_l);

    // Set up the uart at 3pins connector jp6
    let pin_tx = gpioc.pc10.into_alternate_push_pull(&mut gpioc.crh);
    let pin_rx = gpioc.pc11;

    let serial = cx
      .device
      .UART4
      .serial((pin_tx, pin_rx), Config::default().baudrate(Bps(115_200)), &mut rcc);
    // Split the serial struct into a receiving and a transmitting part
    let (mut tx, mut rx) = serial.split();
    rx.listen();

    let (byte_sender, byte_recv) = make_channel!(u8, SERIAL_QUEUE_LEN);

    let (application_sender, application_recv) = make_channel!(FocCommand, COMMAND_QUEUE_LEN);
    let (motor1_sender, motor1_recv) = make_channel!(FocCommand, COMMAND_QUEUE_LEN);
    let (motor2_sender, receiver2) = make_channel!(FocCommand, COMMAND_QUEUE_LEN);
    let command_queues = [application_sender, motor1_sender];

    let (event_sender, event_recv) = make_channel!(FocEvent, EVENT_QUEUE_LEN);

    let cdnet_command = CdnetSlaveCommand::new(byte_recv, command_queues);
    let serial_tx_impl = SerialTxImpl::new(tx);
    let foc_event_sender = FocEventSender::new(serial_tx_impl, event_recv);

    //              motor 0       motor 1    motor 2
    // ---------------------------------------------
    // A            pB1 tim3      pa6 ?     pB9 tim4
    // B            pB0 tim3      pA3 tim2  pA1 tim2
    // C            pA7 tim3      pA2 tim2  pB8 tim4

    // only timer 2 and 3 are used for PWM. Left motor connected to M0 right motor to m1b, m1c and m2b

    // left wheel
    // m0a -> pb1  m0b-> pb0 m0c
    let a7 = gpioa.pa7.into_alternate_push_pull(&mut gpioa.crl);
    let b0 = gpiob.pb0.into_alternate_push_pull(&mut gpiob.crl);
    let b1 = gpiob.pb1.into_alternate_push_pull(&mut gpiob.crl);
    let pins3 = (a7, b0, b1);

    let mut pwm3 = cx
      .device
      .TIM3
      .pwm_hz::<Tim3NoRemap, _, _>(pins3, &mut afio.mapr, 25.kHz(), &mut rcc);

    let channels3 = pwm3.split();

    // Enable clock on each of the channels
    let max = channels3.0.get_max_duty();
    info!("Max duty:{}", max);
    let pwm_driver_l = LeftDriverImpl::new(channels3.2, channels3.1, channels3.0);
    let pwm_l = FocPwm::new(pwm_driver_l, max, 1.0);

    /*
    // right wheel
    // a0 is not used for pwm, but needed to let the pwm2.split() succeed
    // a1 connected to m2B
    let a1 = gpioa.pa1.into_alternate_push_pull(&mut gpioa.crl);
    let a2 = gpioa.pa2.into_alternate_push_pull(&mut gpioa.crl);
    let a3 = gpioa.pa3.into_alternate_push_pull(&mut gpioa.crl);
    let pins2 = (a1, a2, a3);
    let pwm2 = cx
      .device
      .TIM2
      .pwm_hz::<Tim2NoRemap, _, _>(pins2, &mut afio.mapr, 25.kHz(), &mut rcc);

    let channels2 = pwm2.split();

    let pwm_driver_r = RightDriverImpl::new(channels2.0, channels2.1, channels2.2);
    let pwm_r = FocPwm::new(pwm_driver_r, max, 1.0);
    */
    // setup the foc_simple implementations
    let mut foc_l = FocSimple::new(motor1_recv, event_sender.clone(), pwm_l);
    foc_l.set_nr_poles(7);
    foc_l.set_inner_loop_hz(1000);

    /*
    let mut foc_r = FocSimple::new(receiver2, event_sender.clone(), pwm_r);
    foc_r.set_nr_poles(7);
    foc_r.set_inner_loop_hz(1000);
    */

    // Schedule the blinking task
    blink_task::spawn().ok();
    cdnet_event_task::spawn().ok();
    cdnet_command_task::spawn().ok();
    receiver0_task::spawn().ok();

    let counter = 0;
    (
      Shared { foc_l /*foc_r*/ },
      Local {
        rx,
        led,
        sensor_l,
        //sensor_r,
        timer1,
        timer4,
        counter,
        cdnet_command,
        byte_sender,
        application_recv,
        event_sender,
        foc_event_sender,
      },
    )
  }

  #[task(local = [led], priority = 1)]
  async fn blink_task(cx: blink_task::Context) {
    let mut instant = Mono::now();
    loop {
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

  #[task(local = [cdnet_command], priority = 2)]
  async fn cdnet_command_task(context: cdnet_command_task::Context) {
    info!("Cdnet command task started");
    context.local.cdnet_command.task().await;
  }

  #[task(local = [application_recv, event_sender], priority = 2)]
  async fn receiver0_task(cx: receiver0_task::Context) {
    info!("Receiver0` task started");
    let mut data0 = 0;
    loop {
      if let Ok(mut packet) = cx.local.application_recv.recv().await {
        info!("Application got command packet");
        match packet.function() {
          1 => {
            info!("Return info packet to host ");
            let mut result = packet.take_packet();
            CdnetPacket::add_message(&mut result, "Storm32 test");
            _ = cx.local.event_sender.try_send(result).ok()
          }
          5 => {
            info!("Receiver0 .Got: command:{:?}", packet.function());
            let mut nr_send = 0;
            while nr_send < packet.reg_len() {
              CdnetPacket::add_i32(&mut packet, data0);
              data0 += 1;
              nr_send += 4;
            }
            _ = cx.local.event_sender.try_send(packet.take_packet()).ok()
          }
          _ => (),
        };
      }
    }
  }

  // ticker task generating signals with 1000 hrz
  #[task(binds=TIM1_UP, local=[timer1 ], shared=[foc_l], priority = 3)]
  fn tim1_task(mut cx: tim1_task::Context) {
    // high speed inner loop for left
    cx.shared.foc_l.lock(|foc| {
      match foc.update_foc() {
        Ok(_) => (),
        Err(e) => info!("Error:"),
      };
    });
    // high speed inner loop for right

    /* only one motor for now
    cx.shared.foc_r.lock(|foc| {
      match foc.update_foc() {
        Ok(_) => (),
        Err(e) => info!("Error"),
      };
    });
    */

    cx.local.timer1.clear_interrupt(Event::Update);
  }

  // ticker task generating signals with 500 hrz
  #[task(binds=TIM4, local=[timer4, sensor_l, counter], shared=[foc_l],  priority = 3)]
  fn tim4_task(mut cx: tim4_task::Context) {
    let angle_l = cx.local.sensor_l.get_angle();
    if let Ok(a) = angle_l {
      cx.shared.foc_l.lock(|foc| {
        foc.update_angle_from_sensor(a);
      });
    } else {
      info!("l ang err")
    };

    let mut count = cx.local.counter;
    *count += 1;
    if *count >= 5 {
      *count = 0;
      cx.shared.foc_l.lock(|foc| {
        foc.update_100hz();
        foc.handle_command_queue();
      });
    }
    /* only one motor for now
    let angle_r = cx.local.sensor_r.get_angle();
    if let Ok(a) = angle_r {
      cx.shared.foc_r.lock(|foc| {
        foc.update_angle_from_sensor(a);
      });
    } else {
      info!("r ang err")
    };
    */
    cx.local.timer4.clear_interrupt(Event::Update);
  }
  #[task(binds=UART4, local = [byte_sender, rx], priority = 4)]
  fn uart_rx_task(cx: uart_rx_task::Context) {
    while cx.local.rx.is_rx_not_empty() {
      if let Ok(b) = cx.local.rx.read() {
        _ = cx.local.byte_sender.try_send(b);
      }
    }
  }
}
