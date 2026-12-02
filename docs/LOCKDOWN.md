# Lockdown

Source: `src/features/lockdown.rs`.  Tests: `tests/lockdown_tests.rs`.  Layouts, opcodes and status codes are from memory of the specs and have not been checked against them.

Lockdown (admin opcode 24h): the host prohibits or re-allows individual admin commands, Set Features
feature ids, Get Log Page log ids, and Management Interface commands, per interface.

CDW10 (from memory of the spec, unverified): SCP bits 3:0 (0 admin command, 1 Set Features FID,
2 MI command, 3 Get Log Page LID), PRHBT bit 4 (1 prohibit, 0 allow), IFC bits 6:5 (0 in-band admin
queue, 1 out-of-band MI, 2 both), OFI bits 15:8 (the opcode / FID / LID).

Model: the Lockdown command itself can never be prohibited.  A prohibited command completes with
[`NvmeStatus::LOCKDOWN_PROHIBITED`] (MI: [`MIS_PROHIBITED`]) and has no effect.  The table survives a
controller reset and is cleared by a power cycle.
