//! Operator interfaces: the shell (over a UART, USB CDC or telnet transport, each its own feature).

#[cfg(feature = "uart")]
pub mod uart;
#[cfg(feature = "usb")]
pub mod usb;
#[cfg(feature = "telnet")]
pub mod telnet;
#[cfg(feature = "shell")]
pub mod shell;
