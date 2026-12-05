# TCG Opal

Source: `src/cmdset/tcg/opal.rs`.  Tests: `tests/opal_tests.rs`.

**Everything here (UIDs, token encoding, table column numbers, status codes, Level 0 feature layouts) is written
from memory of the TCG Storage Architecture Core and Opal SSC specifications and has not been checked against them.**
It is meant to be driven by this crate's own host API.  A real host tool (sedutil, a Windows or Linux SED stack) has not
been tried and may well disagree with details.

## Transport

* Admin **Security Send (81h)** and **Security Receive (82h)** (OACS bit 0; both listed in the Commands Supported and
  Effects log).  CDW10 = SECP (31:24) and SPSP (23:8), CDW11 = transfer length.  Up to 4096 bytes (the admin staging buffer).
* SECP 00h / SPSP 0: supported protocol list (00h, 01h).  SECP 01h / SPSP 0001h on Receive: **Level 0 Discovery**
  (TPer 0001h, Locking 0002h, Geometry 0003h, Opal SSC V2 0203h).  SECP 01h with ComID 1001h (the only one) carries
  ComPackets.  Anything else is Invalid Field.
* A ComPacket sent with Security Send is processed at once; its response waits for the next Security Receive on the same ComID
  and is delivered once.  An unparsable packet gives no response: Receive returns an empty ComPacket.
* Token layer: tiny / short / medium / long atoms, lists, names, Call, End of Data, End of Session.

## What the TPer does

* **Session manager**: Properties, StartSession (SyncSession back) with optional HostChallenge and HostSigningAuthority,
  EndSession.  One session at a time (a second StartSession returns *No sessions available*).  A controller reset or a power
  cycle ends the session.
* **Admin SP**: authorities Anybody, SID, Admin1 (disabled until the SID enables it).  C_PIN_MSID (readable by anybody) is the initial SID password.
  Set the SID password; Set Admin1's password and Enabled; Get the Locking SP life cycle (8 inactive, 9 active);
  **Activate** the Locking SP (SID or Admin1; Admin1 of the Locking SP starts with the SID password); **Revert**
  (SID only): the whole TPer returns to factory state, the SID password is MSID again, all data is erased.
* **Locking SP** (after Activate): Admin1 and User1..User8 (disabled until Admin1 enables them), their C_PIN rows, the global
  range and ranges 1..8, Locking Info, K_AES key rows, and the ACEs that say which users may set ReadLocked / WriteLocked
  of a range.
  * Range columns: RangeStart, RangeLength, ReadLockEnabled, WriteLockEnabled, ReadLocked, WriteLocked, LockOnReset
    (empty or {power cycle}), ActiveKey.  Only Admin1 sets boundaries, enables and LockOnReset; ReadLocked / WriteLocked
    are settable by Admin1 and by the users listed in that range's ACE.  Ranges may not overlap and must fit in the namespace.
  * Methods: **Get** (cell block with start / end column), **Set** (Values), **Authenticate** (in-session; tries counted),
    **GenKey** (Admin1, on a range's key row: cryptographic erase), **RevertSP** (Admin1: Locking SP back to inactive, data erased).
  * Users may change their own password.
* **Try limit**: 5 wrong passwords lock an authority out (status 12h) until the next power cycle; a correct login clears the count.
* Method status codes: not authorized (1), SP disabled (5), no sessions (7), invalid parameter (0Ch), authority locked out (12h), fail (3Fh).

## Enforcement

For NSID 1 (the primary NVM namespace), while the Locking SP is active, a block is *read locked* (or *write locked*) when its
range has ReadLockEnabled (WriteLockEnabled) and ReadLocked (WriteLocked) set.  Blocks outside every defined range belong to the
global range.  A command that touches any locked block fails with **Access Denied** (SCT 0, SC 86h) and does nothing:

| Command | Needs |
|---|---|
| Read, Compare, Verify | read unlocked |
| Write, Write Zeroes, Write Uncorrectable | write unlocked |
| Trim (Dataset Management) | no write-locked enabled range anywhere (the range list is not parsed) |
| Copy | no locked enabled range anywhere (the descriptors are not parsed) |
| Flush | always allowed |

Ranges with LockOnReset lock again (ReadLocked = ReadLockEnabled, same for write) at every power cycle.  Passwords, ranges and
users are kept across `power_cycle`.

**Persistence.**  With NOR attached, the TPer state is one record of the NOR record log (`nor::KEY_OPAL`): passwords (as their hashes),
the Admin1 and Locking SP state, users, ranges with their locks, key generations and namespace bindings, and the lock ACEs.  A Security
Send that changes any of it completes only once the record is written (Internal Error if it cannot be), so the state survives a
restart of the process or a board's reboot; at boot it is read back and the restart rules apply (sessions end, failed tries and Block
SID clear, LockOnReset ranges lock).  While a transaction is open the record holds the state at its start: uncommitted changes are
never made durable.  The record is compact (values at their factory setting cost a byte or nothing; a fully configured TPer is a few
hundred bytes) and fits the log next to a full error log.  `Ssd::nor_record_unsaved()` reports a record that did not fit.

**Media encryption** (feature `encryption`, `docs/ENCRYPTION.md`): each locking row has its own AES-256-XTS key, sealed under the
Locking SP passwords when the range locks at power on; GenKey replaces the row's key, Revert and RevertSP replace every key, and the
blocks are also deallocated (reads return zeros).  Level 0 reports media encryption only when the cipher really encrypts.  Without
`encryption` nothing is encrypted and the erases are deallocations only.

## PSID and Block SID

* **PSID** (`UID_AUTH_PSID`, PIN row `UID_CPIN_PSID`): an Admin SP authority whose password is the constant `PSID` (a factory value that Revert never changes and no table
  reveals).  A PSID session can run Revert and nothing else.  Host API `opal_psid_revert(psid)`; shell `crypto opal psid-revert <psid> confirm`.
* **Block SID Authentication** (security protocol 02h, ComID 0005h, `opal_block_sid()`): SID authentication is refused (and not counted as a try) until the next power
  cycle; PSID and anonymous sessions are unaffected, and Revert does not lift the block.  Level 0 feature 0402h reports the state (layout from memory, unchecked).
* Passwords are compared in time that does not depend on where they differ.  Failed-attempt counters are still reset by a power cycle, as for a C_PIN with Persistence = False.
  Passwords are kept as PBKDF2-HMAC-SHA-256 hashes.  With `encryption`: a random per-drive salt and 10 000 iterations, and the password also yields the
  key-encryption key that unwraps the sealed media keys (`docs/ENCRYPTION.md`); without it, a fixed salt and 64 iterations.

## Additions (each its own feature)

* **`opal-random`**: the Random method (on ThisSP, any session): up to 32 bytes from the drive's ChaCha20 generator.
* **`opal-mbr`**: the MBRControl table (Enable, Done, DoneOnReset) and the 128 KiB MBR byte table (Get / Set by Admin1).  While Enable is
  set and Done is not, reads of NSID 1's first 128 KiB return the MBR table and writes there are Access Denied; Done is cleared at power
  on when DoneOnReset says so.  Level 0 Locking feature bits 4..6 report it.
* **`opal-datastore`**: one 8 KiB DataStore byte table, Get / Set by Admin1; Level 0 feature 0202h.
* **`opal-sum`**: Single User Mode.  `Activate` with a SingleUserModeSelectionList makes the listed ranges single-user: each range's own
  user (User *n*+1 for range *n*, initial password empty) owns its configuration, locks and password, and Admin1 may not change them.
  Level 0 feature 0201h.
* **`opal-sessions`**: session timeouts (Properties `DefSessionTimeout` 30 s, `MinSessionTimeout` 1 s, `MaxSessionTimeout` 600 s; a
  StartSession may ask for its own) and ComID management on security protocol 02h: VERIFY_COMID_VALID and STACK_RESET (which ends the
  open session and aborts its transaction).
* Shell: `crypto opal mbr` shows the MBR shadow and Single User Mode state.

## Gaps

* No Interface Control; no ACL / ACE tables beyond the lock ACEs; no Next / GetACL methods; one DataStore table; no Admin SP users besides SID / Admin1; Admin SP Admin1 cannot activate the Locking SP unless the SID enabled it.
* Copy and Trim are checked conservatively (see above).
* One ComID, one session, no sequence numbers or acknowledgements.
* Without `encryption` there is no key store and erases are deallocations.  Without NOR attached the state lives in RAM only (it survives
  `power_cycle` of this model, not a restart).
* A locked drive still answers Identify and the logs, and the admin namespace commands do not check locks.

## Configurable Namespace Locking (CNL)

Locking rows are bound to namespaces, so each namespace locks independently.  This follows the crate's reading of CNL **from memory,
unchecked against the specification**; the table layout and the feature descriptor are not verified.

* **Rows** (`opal::ROWS` = 32): 0 = NS 1 global range; 1..=8 = ranges (default NS 1); 9..=21 = the global ranges of the pool NSIDs
  4..=16; 22..=29 = spare rows, not bound; 30..=31 = the global ranges of NSIDs 2 and 3 (compute, SLM).  A namespace without LBAs
  (compute, SLM, and the key-value and zoned namespaces at whatever pool NSID they have) takes no ranges: its global row locks the whole
  namespace.  Column 0x0E is the row's namespace (NSID), 0x0F "Global" (read-only; set for the global rows).
* **Rebinding** a row (setting column 0x0E) needs Admin1, a non-global row and an existing namespace (or 0 to unbind).  It resets
  the row (no range, no locks) and bumps the row's key generation.
* **Checks** use the NSID of the command; LBAs are relative to the namespace.  A namespace with no rows (an unattached or unmade one)
  is never locked.  At most `MAX_RANGES` (8) ranges per namespace.
* **Namespace delete** clears the rows and ACEs bound to it; a namespace created later starts unlocked.
* **GenKey / Revert / RevertSP** erase only the blocks of the row's namespace (clamped to it; skipped when it is not attached).
* **Level 0** feature 0x0403 (16 data bytes: Range_C bit, max key count, unused key count, max ranges per namespace): layout unverified.
* Locks on reset hold for every namespace after a power cycle.

* **Format NVM and Sanitize** respect the locks (`opal_erase_denied`): while the Locking SP is active, Format NVM of a namespace that has a range (or its global range) with write locking enabled **and engaged** completes with Access Denied (SCT 0, SC 86h) and erases nothing; Format of all namespaces (FFFFFFFFh) is denied if any namespace is so locked, and so is a Block Erase Sanitize.  Read locks alone do not bar them.  The compute, SLM, KV and zoned namespaces count through their global rows.  The status code and the "write-lock bars erase" rule are my reading of the TCG / NVMe text from memory, unchecked; the specification may also bar a format on a *read* lock, or define a different status.  Admin commands that do not erase (Namespace Management delete, Firmware Commit) are still not checked.

Tests: `tests/opal_cnl_tests.rs` (`format_and_sanitize_respect_the_locks`).  Trim and Copy keep the conservative "any enabled range" check (see Enforcement), which with CNL is evaluated for the command's namespace only if rows exist for it.

## Other command sets' namespaces (rows 30–31, and the pool rows of the KV and zoned NSIDs)
A read lock denies Read/Compare/Verify, Memory Read, KV Retrieve/Exist/List and Zone Receive on the namespace; a write lock denies Write, Write Zeroes, Trim, Memory Write/Fill, KV Store/Delete, Zone Append and Zone Send; Memory Copy and Copy need both.  Execute needs the compute **and** the SLM namespace open (programs read and write the SLM).  Checked before dispatch, so the command returns Access Denied (SCT 0, SC 86h) without running.  GenKey on such a row erases the namespace (compute: downloaded programs; SLM: zero fill; KV: all keys; ZNS: all zones reset); Revert erases all four.  From memory, unchecked: the TCG text does not define locking rows for these command sets, so this is the crate's own extension.  Test: `the_other_command_sets_namespaces_have_locking_rows`.

## Transactions
Start Transaction (token FBh + status byte) and End Transaction (FCh + status byte: 0 commit, 1 abort) are honoured inside a session, one level deep (a second Start is refused with status 3Fh and leaves the first open; an End with none open also returns 3Fh).  Each is its own packet, as MaxMethods is 1.  A snapshot of the locking state (passwords, users, ranges, ACEs, activation) is taken at Start and restored on abort; the failed-authentication counters are not rolled back.  A method that fails inside a transaction aborts it (the status of that method is returned, a later End returns 3Fh).  Closing the session, a controller reset or a power cycle aborts it.  Cryptographic erases that methods ask for wait for the commit and are dropped on abort; RevertSP is final (it ends the session and is not undone).  **From memory, unchecked:** the token values, the one-level limit, the abort-on-failure rule and the status values.  Host API: `opal_start_transaction`, `opal_end_transaction`.  Tests: `tests/opal_tests.rs` (`a_transaction_*`, `a_failing_method_*`, `erases_wait_for_the_commit`).
