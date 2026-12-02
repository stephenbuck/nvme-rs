# Clearing secrets after Security Send / Security Receive

What the TCG Opal path (`src/cmdset/tcg/opal.rs`) clears once it has used it.  Tested in `tests/security_wipe_tests.rs` against the simulated controller DRAM and host memory only.

**Controller DRAM**
* Security Send reads the ComPacket into a PRP pool page (`admin_data_in_secret`).  The page is zeroed after the TPer has processed it, and also when the transfer fails or the command is dropped part-way (a guard, `PageWipe`, runs before the page goes back to the pool).
* Security Receive assembles the response (Level 0 discovery, the security protocol list or the ComPacket) in a pool page; the same guard zeroes it after the DMA, on every exit.
* The zeroing is a volatile overwrite followed by a compiler fence (`types::wipe`), so the optimizer cannot drop it.

**Heap copies the TPer makes while it works**
* The parsed token tree, the call arguments, the method results and the reply body are held in `Wiped<..>` guards and cleared when `opal_process` returns by any path.  The token encoder (`Enc`) clears its buffer when dropped unfinished.
* The pending response (`response`) is cleared once Security Receive has copied it into the page, when a new Security Send replaces an unread one, when a controller reset drops it, and when the TPer state is dropped.
* A password that is replaced (Set on C_PIN SID / Admin1 / users, Activate's copy of the SID password, a locking reset) is cleared before the old buffer is freed; `Drop` of the TPer state and of each user clears the stored passwords.  The authentication password copied out of the arguments is cleared after the check.

**Host side of the model**: `Ssd::security_send` clears the host buffer it used after the command, and `security_receive` clears it after copying the response out.  (A real host owns its own buffers; this is for the simulated one.)

**Not covered** (listed, not fixed): the live passwords stored in the TPer state (they have to exist; they persist across a power cycle with the rest of the Opal state and in `OpalPersist`); temporary copies the Rust compiler may make on the stack or in registers (moves of small values, `Vec` growth reallocation inside the token encoder, which leaves the old allocation freed without a clear); hash / compare intermediates in `pin_ok` / `try_auth`; the PRP list pages fetched for a transfer (they hold host addresses, not secrets); the PCIe-emulation (`pciem`) bounce buffers and the MCTP/MI path, which carry Security Send/Receive too and were not changed; NOR images of the Opal state, if a build stores them.  The encoder growth case is the likeliest to matter: a password built into a long token stream can leave a freed copy behind.
