# UART

Source: `src/console/uart.rs`.  Tests: `tests/uart_tests.rs`.  A 16550-style UART model, and the shell's console on it.

* Registers (`Ssd::uart_reg_read` / `uart_reg_write`, offsets 0..7): RBR / THR / DLL, IER / DLM, IIR / FCR, LCR, MCR, LSR, MSR, SCR.
  Baud rate = 1.8432 MHz / (16 x divisor) (`UART_CLK_HZ`); the reset value is divisor 1 = 115200, 8N1, FIFOs off.  `uart_init(baud)` programs a rate, 8N1 and the FIFOs.
* 16 byte FIFOs (FCR bit 0), RX trigger level 1 / 4 / 8 / 14, FIFO clear bits.  Without FIFOs: one holding register each way.
  A write to a full transmit FIFO loses the character (`tx_lost`); a receive overrun loses the new character and sets LSR.OE.
* Timing is per character: 1 + data + parity + stop bit times (stop = 2 bits when LCR bit 2 is set), so 87 us at 115200 baud, 1.04 ms at 9600.
  LSR.THRE / TEMT, IIR (receive data at the trigger level, transmitter empty, line status; reading IIR clears the transmitter interrupt)
  and the frame time follow the registers.
* Loopback (MCR bit 4) connects TX to RX inside the chip.
* The wire is simulated: `uart_wire_send(bytes)` (115200 8N1) or `uart_wire_send_with(bytes, WireFormat)` is a terminal typing; `uart_wire_take()` /
  `uart_wire_take_timed()` / `uart_wire_text()` is what the UART has sent.  A wire baud rate more than 3 % off, or a different
  data / parity / stop format, makes every received character a framing error (data 00h, LSR.FE).
* **Shell**: `Ssd::uart_io()` is a `ShellIo`; `ssd.shell_run(&mut ssd.uart_io())` or `ssd.uart_shell_task()` (an infinite task) serve the shell on the UART,
  paced by the baud rate in both directions.  The shell command `uart` prints the configuration, FIFO fill and the counters.

Gaps: no interrupt controller (IIR shows what would interrupt; the shell waits by time instead), no modem control lines (MSR reads 0), no break, parity is
framing only (no parity errors), 5 bit characters use 2 stop bits instead of 1.5, no character timeout interrupt, no DMA, no 16750 features.
The register map and bit meanings are from memory of the 16550 datasheet.
