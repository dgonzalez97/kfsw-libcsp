# K-FSW changes

K-FSW integrates changes to this fork of `libcsp/libcsp` on `develop`.
The flight application pins an exact commit in `west.yml`.

Base: upstream `develop` at `5ba0ccf` (2026-10-17, "ident: Extending the CSP
ident command with application configurable data"), rebased onto on
2026-12-04. It brings in upstream's KISS write-failure propagation
(`a4ecaa5`) and RDP acking fixes (`cba1c7a`, `2d226f8`); the K-FSW changes
below applied on top without conflicts.

| Change | Files | Upstream |
| --- | --- | --- |
| Drop and count KISS frames when the buffer reserve is reached | `src/interfaces/csp_if_kiss.c` | not submitted |
| Keep the KISS frame that follows an empty or cut one | `src/interfaces/csp_if_kiss.c` | not submitted |
| Stamp the source address on loopback sends | `src/csp_io.c` | not submitted |
| Keep the CAN reassembly ABI while building with unused parameter warnings enabled | `src/interfaces/csp_if_can_pbuf.c` | not submitted |
| Bound the wait for a CAN frame to be sent | `src/drivers/can/can_zephyr.c` | not submitted |
| Retain CAN resources until RX and pending TX callbacks finish | `src/drivers/can/can_zephyr.c`, `include/csp/drivers/can_zephyr.h` | not submitted |
| Limit the RDP options a peer asks for; drop RDP packets too short to read | `src/csp_rdp.c` | not submitted |
| Give back the RDP control buffer when its copy cannot be made, and accept the next SYN | `src/csp_rdp.c` | not submitted |
| Wait, for a limited time, for a buffer to send an RDP packet; close the connection when none comes | `src/csp_rdp.c`, `src/csp_rdp_queue.c`, `src/csp_rdp_queue.h` | not submitted |
| Keep an RDP connection attempt going when an old connection is reset | `src/csp_rdp.c` | not submitted |
| Close the connections nobody accepted together with their socket | `src/csp_port.c`, `src/csp_conn.c`, `src/csp_conn.h` | not submitted |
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

KISS RX uses fallible task/ISR allocation and keeps the existing two-buffer
reserve. On exhaustion it counts a drop, skips the frame and resumes at FEND.
Previously `get_always()` consumed the reserve and called the panic hook, then
spun forever before the NULL skip-frame branch could run.

A KISS frame without a payload, such as a zero byte read from a line break
between two delimiters, left the decoder waiting for payload. It then took the
command byte of the next frame for data, and that good frame failed its CRC. A
delimiter after an escape byte was skipped, which joined two frames.

The SYN of an RDP peer sets the window and every timeout of the connection.
They were taken as sent: a timeout of 24 days kept a connection slot for ever, a
window of zero blocked the sender, and a window above `CSP_RDP_MAX_WINDOW`
overran the retransmission queue, which drops the copy without a word. The
window is now 1 to `CSP_RDP_MAX_WINDOW`, the connection timeout 1 to 60 s, the
packet timeout 0.1 to 30 s and the ACK timeout at most the packet timeout. The
wire format is unchanged, and the usual libcsp settings are inside the limits.

`csp_send()` returns nothing, so a caller never learned that RDP had no buffer
for the copy it keeps, and the peer received the next packet as if nothing was
missing. `csp_rdp_send()` now waits for the window, the queue and the buffer
together, for one connection timeout at most, and then resets the connection.

Hosted interrupted-FTP traces at 512 and 65,536 written bytes account for all
32 buffers at the panic: 31 in the router FIFO and one delivered to its waiting
reader. A reconnect replays queued RDP control and PUT data from the interrupted
connection. The cooperative UART reader can admit this burst before the router
resumes. No outstanding connection/RDP retention or unmatched release was found
at exhaustion. Bounded admission lets that finite burst drain; it does not change
global panic semantics, buffer counts or scheduling. Physical overload and
reconnect recovery still require hardware acceptance.

Rules for this fork:

- One commit per change, each with a reason in the message.
- Rebase private work on upstream `develop` before integration. Keep published history intact.
- Keep this file current. When it lists nothing, the fork is only a stable pin.
