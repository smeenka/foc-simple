use foc_simple::{CdnetPacket, EFocEvent, EVENT_QUEUE_LEN};
use rtic_sync::channel::Receiver;
use snr8503x_hal::serial::SerialTx;

pub struct EventSender {
  // user request
  serial: SerialTx,
  event_queue: Receiver<'static, EFocEvent, EVENT_QUEUE_LEN>,
  _id: u8,
}

impl EventSender {
  pub fn new(serial: SerialTx, _id: u8, event_queue: Receiver<'static, EFocEvent, EVENT_QUEUE_LEN>) -> Self {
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
        for b in buffer {
          _ = self.serial.write_u8(*b);
          cortex_m::asm::delay(24); // 0.5 us extra stop time, to be able to deal with the nox exact baudrate
        }
      }
    }
  }
}
