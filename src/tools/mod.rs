// pub(crate) mod foc_command_line;
pub(crate) mod foc_event_sender;
pub(crate) mod foc_pid;
pub(crate) mod shaft_position;

#[cfg(not(feature = "api_cdnet"))]
pub(crate) mod foc_command_line;
