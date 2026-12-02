//! Operator interfaces: the shell (over a UART or USB CDC transport, each its own feature), service supervisor.

#[cfg(feature = "uart")]
pub mod uart;
#[cfg(feature = "usb")]
pub mod usb;
#[cfg(feature = "telnet")]
pub mod telnet;
#[cfg(feature = "shell")]
pub mod shell;
#[cfg(feature = "supervisor")]
pub mod supervisor;
