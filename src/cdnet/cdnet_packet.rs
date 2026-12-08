use crate::{CD_MESSAGE_LEN, CD_PACKET_LEN, FocEvent};
use crc16::{MODBUS, State};
use defmt::info;
use fixed::types::I16F16;

/// this struct can deserialize an incoming byte frame into a packet
/// At the same time a packet is prepared which eventually can be send back to the host
#[derive(Clone, Debug)]
pub struct CdnetPacket {
  packet: [u8; CD_PACKET_LEN],
  sub_function: u8,
  reg_len: u8,  // nr of bytes to return
  register: u8, // only the LSB of the u16 register is send to the motor
  queue_nr: u8, // MSB of the register defines the queue to which the LSB register will be send
  idx: usize,
}

impl CdnetPacket {
  pub fn new(buf: &[u8]) -> Self {
    let mut packet = [0; CD_PACKET_LEN];

    packet[0] = buf[1]; //slave id
    packet[1] = buf[0]; //host id
    packet[2] = buf[2]; // message length
    packet[3] = buf[4]; // function: info
    packet[4] = buf[3]; // host port
    let mut idx = 6;

    let sub_function = buf[5];
    let reg_len = buf[8];

    let register = buf[6]; // LSB  of u16 register address
    let queue_nr = buf[7]; // MSB of register, defines the queue to which te register will be send
    let mut _error = 0_u8;
    if packet[3] == 5 {
      match sub_function {
        0 | 1 => {
          // read and read defailt
          if buf[2] != 6 {
            _error = 1;
            info!("Packet len not 6!");
          }
          packet[2] = reg_len + 5;
          idx = 6; // for reading the returned content starts at index 6, the register info is missing
        }
        0x20_ | 0xA0 => {
          // write with and without ack
          let plen = buf[2] as usize;
          for i in 5..plen + 3 {
            if i < CD_MESSAGE_LEN {
              packet[i] = buf[i];
            }
          }
          idx = 8; // for writing the content is after the register info
        }
        _ => {
          info!("Unknown sub function");
        }
      }
    }
    CdnetPacket {
      packet,
      sub_function,
      reg_len,  // nr of bytes to return
      register, // only the LSB of the u16 register is send to the motor
      queue_nr, // MSB of the register defines the queue to which the LSB register will be send
      idx,
    }
  }

  pub fn len(&self) -> u8 {
    self.packet[2]
  }
  pub fn idx(&self) -> usize {
    self.idx
  }
  pub fn function(&self) -> u8 {
    self.packet[3]
  }
  pub fn sub_function(&self) -> u8 {
    self.sub_function
  }
  pub fn is_read_reg(&self) -> bool {
    self.packet[3] == 5
      && match self.sub_function {
        0x0 | 0x1 => true,
        _ => false,
      }
  }
  pub fn register(&self) -> u8 {
    self.register
  }
  pub fn is_read_default(&self) -> bool {
    self.packet[3] == 5 && self.sub_function == 1
  }
  pub fn with_response(&self) -> bool {
    (self.packet[3] == 5) && self.sub_function == 0x20
  }
  pub fn mark_write_return(&mut self) {
    self.packet[2] = 3;
    self.packet[5] = 0;
  }
  pub fn set_error(&mut self, error: u8) {
    self.packet[5] = error;
  }
  pub fn has_error(&self) -> bool {
    self.packet[5] > 0
  }
  pub fn reg_len(&self) -> u8 {
    self.reg_len
  }
  pub fn queue_nr(&self) -> u8 {
    self.queue_nr
  }
  /// take packet from this object and invalidate (drop_) the object
  pub fn take_packet(self) -> FocEvent {
    self.packet
  }
  pub fn add_data(&mut self, data: &[u8]) {
    for d in data {
      if self.idx < CD_MESSAGE_LEN + 3 {
        self.packet[self.idx] = *d;
        self.idx += 1;
      }
    }
    self.packet[2] = self.idx as u8 - 3;
  }
  pub fn add_u8(&mut self, value: u8) {
    let data = value.to_le_bytes();
    self.add_data(&data);
  }
  pub fn add_i16(&mut self, value: i16) {
    let data = value.to_le_bytes();
    self.add_data(&data);
  }
  pub fn add_u16(&mut self, value: u16) {
    let data = value.to_le_bytes();
    self.add_data(&data);
  }
  pub fn add_i32(&mut self, value: i32) {
    let data = value.to_le_bytes();
    self.add_data(&data);
  }
  pub fn add_i16f16(&mut self, value: I16F16) {
    let f: f32 = value.to_num();
    let data = f.to_le_bytes();
    self.add_data(&data);
  }
  pub fn fetch_u8(&mut self) -> u8 {
    let i = self.idx;
    if i < CD_MESSAGE_LEN - 1 {
      let data = self.packet[i];
      self.idx += 1;
      data
    } else {
      0
    }
  }

  pub fn fetch_i16(&mut self) -> i16 {
    let i = self.idx;
    if i < CD_MESSAGE_LEN - 2 {
      let data = [self.packet[i], self.packet[i + 1]];
      self.idx += 2;
      i16::from_ne_bytes(data)
    } else {
      0
    }
  }
  pub fn fetch_i32(&mut self) -> i32 {
    let i = self.idx;
    if i < CD_MESSAGE_LEN - 4 {
      let data = [
        self.packet[i],
        self.packet[i + 1],
        self.packet[i + 2],
        self.packet[i + 3],
      ];
      self.idx += 4;
      i32::from_ne_bytes(data)
    } else {
      0
    }
  }
  pub fn fetch_i16f16(&mut self) -> I16F16 {
    let i = self.idx;
    if i < CD_MESSAGE_LEN - 4 {
      let data = [
        self.packet[i],
        self.packet[i + 1],
        self.packet[i + 2],
        self.packet[i + 3],
      ];
      let f = f32::from_ne_bytes(data);
      self.idx += 4;
      I16F16::from_num(f)
    } else {
      I16F16::ZERO
    }
  }

  /// The already present return packet is prepared for sending.
  /// The correct length is set, and the crc is added to the packet
  /// Returned is a byte slice, which can be send to the remote host
  pub fn prepare_return_packet(packet: &mut [u8]) -> &[u8] {
    let mut mlen = packet[2] as usize;
    if mlen > CD_MESSAGE_LEN {
      mlen = CD_MESSAGE_LEN;
      packet[2] = mlen as u8;
    }
    let plen = mlen + 3;
    let crc = State::<MODBUS>::calculate(&packet[0..plen]);
    packet[plen] = (crc & 0xFF) as u8;
    packet[plen + 1] = ((crc >> 8) & 0xFF) as u8;
    &packet[0..(plen + 2)]
  }

  /// Constructor for a debug package, for adding log messages
  pub fn debug_packet(my_id: u8, message: &str) -> FocEvent {
    let mut packet = [0; CD_PACKET_LEN];
    packet[0] = my_id; // function: info
    packet[3] = 0x40; // host port
    packet[4] = 0x9; // function port
    CdnetPacket::add_message(&mut packet, message);
    packet
  }
  /// add a textual message to the debug packet
  pub fn add_message(packet: &mut [u8], message: &str) {
    let mut idx = 5;
    for b in message.as_bytes() {
      if idx < (CD_MESSAGE_LEN - 1) {
        packet[idx] = *b;
        idx += 1;
      }
    }
    packet[idx] = 10; // add newline
    idx += 1;
    packet[2] = idx as u8 - 3; // the lenght of the content only, without crc and the 3 start bytes
  }
  /// Constructor for a graph package, for adding visual graph data
  pub fn graph_packet(my_id: u8, channel: u8, time: u16) -> CdnetPacket {
    let mut packet = [0; CD_PACKET_LEN];
    packet[0] = my_id; // function: info
    packet[3] = 0x40 | channel; // host port
    packet[4] = 0xA; // funcion

    let mut packet = CdnetPacket {
      packet,
      sub_function: 0,
      reg_len: 0,  // nr of bytes to return
      register: 0, // only the LSB of the u16 register is send to the motor
      queue_nr: 0, // MSB of the register defines the queue to which the LSB register will be send
      idx: 5,
    };
    CdnetPacket::add_u16(&mut packet, time);
    packet
  }
}
