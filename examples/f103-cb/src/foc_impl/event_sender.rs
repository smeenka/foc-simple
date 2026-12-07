use defmt::info;
use foc_simple::{CdnetPacket, EFocEvent, EVENT_QUEUE_LEN};
use rtic_sync::channel::Receiver;
use stm32f1xx_hal::pac::USART2;
use stm32f1xx_hal::serial::Tx;

pub struct EventSender {
  // user request
  serial: Tx<USART2>,
  event_queue: Receiver<'static, EFocEvent, EVENT_QUEUE_LEN>,
  _id: u8,
}

impl EventSender {
  pub fn new(serial: Tx<USART2>, _id: u8, event_queue: Receiver<'static, EFocEvent, EVENT_QUEUE_LEN>) -> Self {
    EventSender {
      serial,
      event_queue,
      _id,
    }
  }
  pub async fn task(&mut self) {
    loop {
      if let Ok(mut packet) = self.event_queue.recv().await {
        let buffer = CdnetPacket::prepare_return_packet(&mut packet);
        if let Err(_) = self.serial.bwrite_all_u8(buffer) {
          info!("Error rcx");
        }
      }
    }
  }
}
