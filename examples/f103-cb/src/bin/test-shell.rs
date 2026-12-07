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
use stm32f1xx_hal::pac::{TIM2, TIM3};

systick_monotonic!(Mono, 1000);

#[app(device = stm32f1xx_hal::pac, peripherals = true, dispatchers = [SPI1, SPI2])]
mod app {
  use super::*;
  use f103_cb::foc_impl::event_sender::EventSender;
  use f103_cb::foc_impl::pwm_driver::PwmDriverImpl;
  use fixed::types::I16F16;
  use foc_simple::cdnet::{CdnetPacket, CdnetSlaveCommand};
  use foc_simple::foc::foc_simple::FocSimple;
  use foc_simple::foc::EFocMode;
  use foc_simple::foc::{foc_pwm::FocPwm, EModulation, FocHallSensor};
  use foc_simple::{EFocCommand, EFocEvent, COMMAND_QUEUE_LEN, EVENT_QUEUE_LEN, SERIAL_QUEUE_LEN};
  use rtic_monotonics::fugit::{Instant, Rate, RateExtU32};
  use rtic_sync::{channel::*, make_channel};
  use stm32f1xx_hal::gpio::{PA15, PB10, PB14};
  use stm32f1xx_hal::prelude::_stm32f4xx_hal_timer_TimerExt;
  use stm32f1xx_hal::{
    afio::AfioExt,
    flash::FlashExt,
    gpio::{Edge, ExtiPin, GpioExt, Input, Output, PullUp, PushPull, PA0, PA10, PA2, PA4, PB2, PC13},
    pac::{Peripherals, USART2},
    rcc::{self, Clocks, RccExt},
    serial::{Config, Rx, Serial, Tx},
    time::{Bps, KiloHertz},
    timer::CounterHz,
    timer::{Channel, Event, PwmExt, Tim1NoRemap, Tim2NoRemap, Timer},
  }; /* bring dependencies into scope */

  #[shared]
  struct Shared {
    foc_simple: FocSimple<PwmDriverImpl>,
  }

  #[local]
  struct Local {
    rx: Rx<USART2>,
    led: PB2<Output<PushPull>>,
    hall1: PA15<Input<PullUp>>,
    hall2: PB14<Input<PullUp>>,
    hall3: PB10<Input<PullUp>>,
    timer2: CounterHz<TIM2>,
    timer3: CounterHz<TIM3>,
    event_sender: EventSender,
    cdnet_command: CdnetSlaveCommand,
    receiver0: Receiver<'static, EFocCommand, COMMAND_QUEUE_LEN>, // "application" queue
    event0: Sender<'static, EFocEvent, EVENT_QUEUE_LEN>,
    sender_rxb: Sender<'static, u8, SERIAL_QUEUE_LEN>,
  }

  #[init]
  fn init(mut cx: init::Context) -> (Shared, Local) {
    // Setup clocks
    let mut flash = cx.device.FLASH.constrain();
    let mut rcc = cx
      .device
      .RCC
      .freeze(rcc::Config::hsi().sysclk(72.MHz()).pclk1(36.MHz()), &mut flash.acr);
    let mut afio = cx.device.AFIO.constrain(&mut rcc);

    // Initialize Mono interrupt & clocks
    Mono::start(cx.core.SYST, 36_000_000);

    info!("Interactive command shell for foc-simple");

    let mut gpioa = cx.device.GPIOA.split(&mut rcc);
    let mut gpiob = cx.device.GPIOB.split(&mut rcc);
    let mut gpioc = cx.device.GPIOC.split(&mut rcc);

    let led = gpiob.pb2.into_push_pull_output(&mut gpiob.crl);

    // disable jtag
    let (pa15, _pb3, _pb4) = afio.mapr.disable_jtag(gpioa.pa15, gpiob.pb3, gpiob.pb4);

    // Instantiate TIM2 that will be used to create the a fast ticker,
    let mut timer2 = cx.device.TIM2.counter_hz(&mut rcc);
    timer2.start(5000.Hz()).unwrap();
    // Generate an interrupt when the timer expires
    timer2.listen(Event::Update);

    // Instantiate TIM3 that will be used to create the 100 hz ticker
    let mut timer3 = cx.device.TIM3.counter_hz(&mut rcc);
    timer3.start(100.Hz()).unwrap();
    // Generate an interrupt when the timer expires
    timer3.listen(Event::Update);

    let mut hall1 = pa15.into_pull_up_input(&mut gpioa.crh);
    hall1.make_interrupt_source(&mut afio);
    hall1.enable_interrupt(&mut cx.device.EXTI);
    hall1.trigger_on_edge(&mut cx.device.EXTI, Edge::RisingFalling);

    let mut hall2 = gpiob.pb14.into_pull_up_input(&mut gpiob.crh);
    hall2.make_interrupt_source(&mut afio);
    hall2.enable_interrupt(&mut cx.device.EXTI);
    hall2.trigger_on_edge(&mut cx.device.EXTI, Edge::RisingFalling);

    let mut hall3 = gpiob.pb10.into_pull_up_input(&mut gpiob.crh);
    hall3.make_interrupt_source(&mut afio);
    hall3.enable_interrupt(&mut cx.device.EXTI);
    hall3.trigger_on_edge(&mut cx.device.EXTI, Edge::RisingFalling);

    // pwm channels
    let a0 = gpioa.pa8.into_alternate_push_pull(&mut gpioa.crh);
    let b0 = gpioa.pa9.into_alternate_push_pull(&mut gpioa.crh);
    let c0 = gpioa.pa10.into_alternate_push_pull(&mut gpioa.crh);
    let pins = (a0, b0, c0);

    // channel enable
    let ea0 = gpioc.pc10.into_push_pull_output(&mut gpioc.crh);
    let eb0 = gpioc.pc11.into_push_pull_output(&mut gpioc.crh);
    let ec0 = gpioc.pc12.into_push_pull_output(&mut gpioc.crh);

    let mut pwm = cx
      .device
      .TIM1
      .pwm_hz::<Tim1NoRemap, _, _>(pins, &mut afio.mapr, 25.kHz(), &mut rcc);
    pwm.enable(Channel::C1);
    pwm.enable(Channel::C2);
    pwm.enable(Channel::C3);
    let channels = pwm.split();
    // Enable clock on each of the channels
    let max = channels.0.get_max_duty();
    info!("Max duty:{}", max);

    let mut pwm_driver = PwmDriverImpl::new(
      channels.0,
      channels.1,
      channels.2,
      ea0.erase(),
      eb0.erase(),
      ec0.erase(),
    );
    let mut foc_pwm = FocPwm::new(pwm_driver, max, 1.0);

    // USART2
    let pin_tx = gpioa.pa2.into_alternate_push_pull(&mut gpioa.crl);
    let pin_rx = gpioa.pa3;

    // Set up the usart device.
    let serial = Serial::new(
      cx.device.USART2,
      (pin_tx, pin_rx),
      Config::default().baudrate(Bps(115_200)),
      &mut rcc,
    );

    // Split the serial struct into a receiving and a transmitting part
    let (tx, mut rx) = serial.split();

    rx.listen();
    let (sender_rxb, receiver_rxb) = make_channel!(u8, SERIAL_QUEUE_LEN);

    let (sender0, receiver0) = make_channel!(EFocCommand, COMMAND_QUEUE_LEN);
    let (sender1, receiver1) = make_channel!(EFocCommand, COMMAND_QUEUE_LEN);
    let command_queues = [sender0, sender1];

    let (sender_ev, receiver_ev) = make_channel!(EFocEvent, EVENT_QUEUE_LEN);

    let cdnet_command = CdnetSlaveCommand::new(receiver_rxb, command_queues);
    let event_sender = EventSender::new(tx, 0x20, receiver_ev);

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
        rx,
        led,
        hall1,
        hall2,
        hall3,
        timer2,
        timer3,
        event_sender,
        cdnet_command,
        sender_rxb,
        receiver0,
        event0: sender_ev,
      },
    )
  }

  #[task(local = [led], priority = 2)]
  async fn blink_task(cx: blink_task::Context) {
    let mut instant = Mono::now();
    loop {
      cx.local.led.toggle();
      instant += 1.secs();
      Mono::delay_until(instant).await;
    }
  }

  #[task(local = [event_sender], priority = 1)]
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

  #[task(local = [receiver0, event0], priority = 2)]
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
            CdnetPacket::add_message(&mut result, "Cdnet Test Device");
            _ = cx.local.event0.try_send(result).ok()
          }
          5 => {
            info!("Receiver motor 1.Got: command:{:?}", packet.function());
            let mut nr_send = 0;
            while nr_send < packet.reg_len() {
              CdnetPacket::add_i32(&mut packet, data0);
              data0 += 1;
              nr_send += 4;
            }
            _ = cx.local.event0.try_send(packet.take_packet()).ok()
          }
          _ => (),
        };
      }
    }
  }

  //  hall sensor
  #[task(binds=EXTI15_10,  local=[hall1, hall2, hall3 ], shared=[foc_simple], priority = 3)]
  fn hall_sensor(mut cx: hall_sensor::Context) {
    let h1 = cx.local.hall1;
    let h2 = cx.local.hall2;
    let h3 = cx.local.hall3;
    h1.clear_interrupt_pending_bit();
    h2.clear_interrupt_pending_bit();
    h3.clear_interrupt_pending_bit();
    let mut phase = 0;
    if h1.is_high() {
      phase |= 1;
    }
    if h2.is_high() {
      phase |= 2;
    }
    if h3.is_high() {
      phase |= 4;
    }
    let state = FocHallSensor::calc_hall_state(phase);
    cx.shared.foc_simple.lock(|foc| {
      foc.update_angle_from_hall(state);
    });
  }
  // ticker task generating signals with 25 Khrz
  #[task(binds=TIM2, local=[timer2],shared=[foc_simple], priority = 4)]
  fn timer2_task(mut cx: timer2_task::Context) {
    cx.shared.foc_simple.lock(|foc| {
      match foc.update_foc() {
        Ok(_) => (),
        Err(e) => info!("Error"),
      };
    });
    cx.local.timer2.clear_interrupt(Event::Update);
  }

  // ticker task generating signals with 25 Khrz
  #[task(binds=TIM3, local=[timer3],shared=[foc_simple], priority = 3)]
  fn timer3_task(mut cx: timer3_task::Context) {
    cx.shared.foc_simple.lock(|foc| {
      foc.update_100hz();
      foc.handle_command_queue();
    });
    cx.local.timer3.clear_interrupt(Event::Update);
  }
  #[task(binds=USART2, local = [sender_rxb, rx], priority = 2)]
  fn uart2_rx_task(cx: uart2_rx_task::Context) {
    while cx.local.rx.is_rx_not_empty() {
      if let Ok(b) = cx.local.rx.read() {
        _ = cx.local.sender_rxb.try_send(b);
      }
    }
  }
}
