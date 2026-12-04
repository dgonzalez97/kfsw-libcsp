# K-FSW changes

Fork of `libcsp/libcsp`. K-FSW pins a revision of the `kfsw` branch in its
`west.yml`, so the pin cannot move under a release.

Base: upstream `develop` at `5ba0ccf` (2026-10-17, "ident: Extending the CSP
ident command with application configurable data"), rebased onto on
2026-12-04 (B046). It brings in upstream's KISS write-failure propagation
(`a4ecaa5`) and RDP acking fixes (`cba1c7a`, `2d226f8`); the K-FSW changes
below applied on top without conflicts.

| Change | Files | Upstream |
| --- | --- | --- |
| Stamp the source address on loopback sends | `src/csp_io.c` | not submitted |
| Bound the wait for a CAN frame to be sent | `src/drivers/can/can_zephyr.c` | not submitted |
| Retain CAN resources until RX and pending TX callbacks finish | `src/drivers/can/can_zephyr.c`, `include/csp/drivers/can_zephyr.h` | not submitted |
| Zephyr option to leave the build date out of CMP ident | `zephyr/Kconfig`, `zephyr/CMakeLists.txt` | not submitted |

`csp_send_direct()` short-circuits packets addressed to the local node straight
to `csp_if_lo` without passing through `send_packet()`, which is what applies
the outgoing interface address. The packet keeps `src = 0`, so the peer answers
node 0 and the reply leaves through the default route: `csp ping <own address>`
returns -3 and an RDP connection to the local address is refused. The fix runs
the loopback send through `send_packet()` like every other interface.

`csp_can_tx_frame()` passed no completion callback, so `can_send()` blocked until
the frame was acknowledged while its timeout only covered waiting for a mailbox.
A node alone on the bus held the calling thread indefinitely. The fix waits for a
callback with the same timeout.

CAN stop keeps its interface, context, queue and RX stack slot when controller
stop, pending TX completion or RX join fails. The caller can retry stop; an
already stopped controller does not prevent cleanup. RX stack slots belong to
individual contexts, so stopping an earlier interface cannot release a later
thread's stack. Failed startup rollback also retains resources if RX cannot
join, leaving the interface discoverable for explicit stop. Stop returns
`CSP_ERR_BUSY` and changes nothing while a sender holds the transmit lock, so it
cannot free the context a frame in flight is waiting on. Lifecycle callers must
serialize changes and quiesce other interface users before stopping.

`CSP_REPRODUCIBLE_BUILDS` exists upstream but the Zephyr module could not set
it, so a CMP ident reply always carried the compile date of
`csp_cmp_ident.c`. That file is rarely rebuilt, so the date said nothing about
the running image. `CONFIG_CSP_REPRODUCIBLE_BUILDS` turns the option on.

Rules for this fork:

- One commit per change, each with a reason in the message.
- Rebase onto upstream `develop`; do not merge upstream into `kfsw`.
- Keep this file current. When it lists nothing, the fork is only a stable pin.
