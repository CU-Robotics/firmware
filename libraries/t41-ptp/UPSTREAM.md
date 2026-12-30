# Upstream

This library is based on [IMS-AS-LUH/t41-ptp](https://github.com/IMS-AS-LUH/t41-ptp), with local changes for compatibility with our newer IEEE 1588-enabled QNEthernet fork and standalone firmware build system.

## Local patches

- **`ptp-base.h`**: Explicitly include `<cstdint>` and `<ctime>` to make the header self-contained.
- **`ptp-base.cpp`**: Replace the removed `EthernetIEEE1588.offsetTimer()` API with a helper using `readTimer()` and `writeTimer()`. Normalize negative nanosecond remainders to maintain a valid `timespec`.
- **`ptp-base.cpp`**: Parenthesize the delay-response condition so that both message types (3 and 9) require slave mode, resolving a `-Wparentheses` warning.
- **`ptp-base.cpp`, `ptp-base.h`, `l3ptp.*`**: Bound the slave's wait for the Delay_Req TX timestamp. Upstream ignores the send result and busy-waits with no timeout, so a failed send (e.g. link down) hangs the caller forever. `sendPTPMessage()` now returns whether the send worked; on failure, or after 1 ms without a timestamp, the exchange is skipped. The master-side `syncMessage()` still waits with no timeout.
- **`ptp-base.cpp`**: Adapt `updateController()` to a master with software timestamps, whose noise is far above upstream's limits:
  - The drift limit for frequency mode is raised from 1 us/s to 100 us/s, and the offset limit for coarse mode from 1 us to 200 us. Coarse mode doesn't learn the drift, so its limit has to be larger than the offset that normal drift builds up between updates.
  - The drift error limit is raised from 100 us/s to 1 ms/s, so that the slave can follow NTP corrections to the master's clock.
  - `getLockCount()` counts syncs within these limits (offset under 200 us) instead of offsets under 100 ns.
- **`ptp-base.cpp`, `ptp-base.h`**: Add `isSynced()`, which checks both the lock count and how recent the last good sync was. The lock count alone keeps its last value when the master goes away. `reset()` now also clears the lock count.
- **`ptp-base.cpp`**: Skip exchanges with a negative delay. They aren't physically possible, so their timestamps can't be from the same exchange.
- **`ptp-base.cpp`**: Clear leftover timestamps when a new Delay_Req is sent. Upstream could combine a late or leftover response with the next exchange, which gave a delay of about -0.5 s.
- **`l3ptp.cpp`**: Raise the sockets' receive queues from QNEthernet's default of 1 packet to 4. Messages that arrive between two polls, like Announce and Follow_Up, could overwrite each other, and the exchange was lost.
- **`l3ptp.cpp`**: Replace the private three-argument `beginMulticast()` calls with `beginMulticastWithReuse()` and check the returned socket initialization status.

## Removed files

- `doc/` and `examples/`, to keep the repository small. The README links to upstream's copies instead.

## Firmware build configuration

- Exclude `l2ptp.cpp` from compilation. We use UDP/IPv4 PTP exclusively and do not require QNEthernet's raw Ethernet frame API.
- Enable lwIP IGMP support and multicast group allocation for PTP multicast reception.
- Use the existing Teensy TimeLib implementation; no additional dependency is required.

## Optional development changes

- Round frequency corrections explicitly when passing them to the newer integer-valued `adjustFreq()` API.
- Enable upstream diagnostic logging during synchronization testing; disable it for normal operation.

The controller limits change when the upstream synchronization algorithm applies each kind of correction, but not the corrections themselves. The other changes are intended to preserve it, apart from the delay-response condition, which is a minor behavior correction. The controller gains are also lowered from the defaults (Kp 1.0, Ki 0.5) to 0.5 and 0.1, in `EthernetComms::init()`. Recheck the patches when updating either dependency.
