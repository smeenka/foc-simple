use crate::{
  CD_MESSAGE_LEN, CD_PACKET_LEN, COMMAND_QUEUE_LEN, COMMAND_QUEUE_NR, EFocCommand, SERIAL_QUEUE_LEN, cdnet::CdnetPacket,
};
use crc16::{MODBUS, State};
use defmt::info;
use rtic_sync::channel::{Receiver, Sender};

const DEBUG_PACKET_LEN_NOCRC: usize = CD_PACKET_LEN - 2;

pub struct CdnetSlaveCommand {
  // user request
  receiver_rxb: Receiver<'static, u8, SERIAL_QUEUE_LEN>,
  command_queues: [Sender<'static, EFocCommand, COMMAND_QUEUE_LEN>; COMMAND_QUEUE_NR],
}
enum EParseState {
  SenderId,
  RecieverId,
  Length,
  Payload,
  Checksum1,
  Checksum2,
}

impl CdnetSlaveCommand {
  pub fn new(
    receiver_rxb: Receiver<'static, u8, SERIAL_QUEUE_LEN>,
    command_queues: [Sender<'static, EFocCommand, COMMAND_QUEUE_LEN>; COMMAND_QUEUE_NR],
  ) -> Self {
    CdnetSlaveCommand {
      receiver_rxb,
      command_queues,
    }
  }
  pub async fn task(&mut self) {
    let mut parse_state = EParseState::SenderId;
    let mut packet_idx = 0_usize;
    let mut packet_crc = 0_u16;
    let mut packet = [0_u8; 128];

    loop {
      if let Ok(c) = self.receiver_rxb.recv().await {
        parse_state = match parse_state {
          EParseState::SenderId => {
            // assume the sender ID must always be zero. This to resync the packet after crc error
            if c == 0 {
              packet[0] = c;
              EParseState::RecieverId
            } else {
              EParseState::SenderId
            }
          }
          EParseState::RecieverId => {
            packet[1] = c;
            EParseState::Length
          }
          EParseState::Length => {
            if c > CD_MESSAGE_LEN as u8 {
              info!("Invalid length");
              EParseState::SenderId
            } else {
              packet[2] = c;
              packet_idx = 3;
              EParseState::Payload
            }
          }
          EParseState::Payload => {
            packet[packet_idx] = c;
            /*
            if packet_idx == 4 {
              match c {
                1 | 5| 6 => {
                  packet_idx += 1;
                  parse_state     // assume packet must be longer than 4
                }
                _ => {
                  info!("Invalid function");
                  EParseState::SenderId
                }
              }
            } else {
              if packet_idx >= ((packet[2] + 3) as usize) {
                EParseState::Checksum1
              } else {
                packet_idx += 1;
                parse_state
              }
            }
            */
            packet[packet_idx] = c;
            packet_idx += 1;
            if packet_idx >= ((packet[2] + 3) as usize) {
              EParseState::Checksum1
            } else {
              parse_state
            }
          }
          EParseState::Checksum1 => {
            packet_crc = c as u16; // little endian,  firstbyte is low value
            EParseState::Checksum2
          }
          EParseState::Checksum2 => {
            packet_crc += (c as u16) * 256; // little endian, second byte is high value
            let buf = &packet[0..((packet[2] + 3) as usize)];
            let calculated = State::<MODBUS>::calculate(buf);
            // info!("CRC calculated:{} crc:{}", calculated, packet_crc);
            if calculated == packet_crc {
              self.parse_packet(&packet).await; // note the the full packet is referenced, not the buf
            } else {
              info!("CRC error.");
            }
            EParseState::SenderId
          }
        }
      }
    }
  }

  async fn parse_packet(&mut self, buf: &[u8]) {
    let packet = CdnetPacket::new(buf);
    let function_nr = buf[4];
    match function_nr {
      // function byte
      1 => {
        self.command_queues[0].try_send(packet).ok();
      }
      5 => {
        let queue_nr = packet.queue_nr() as usize;
        if queue_nr < self.command_queues.len() {
          if let Err(_) = self.command_queues[queue_nr].send(packet).await {
            info! {"Error while sending command"};
          }
        }
      }
      6 => {
        info!("Fast read/write, Not implemented yet");
      }
      _ => {
        info!("Unknown function: {}. Error!", function_nr);
      }
    }
  }
}
