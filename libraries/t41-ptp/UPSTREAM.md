# Upstream

This library is based on [IMS-AS-LUH/t41-ptp](https://github.com/IMS-AS-LUH/t41-ptp), with local changes for compatibility with our newer IEEE 1588-enabled QNEthernet fork and standalone firmware build system.

## Local patches

- **`ptp-base.h`**: Explicitly include `<cstdint>` and `<ctime>` to make the header self-contained.
- **`ptp-base.cpp`**: Replace the removed `EthernetIEEE1588.offsetTimer()` API with a helper using `readTimer()` and `writeTimer()`. Normalize negative nanosecond remainders to maintain a valid `timespec`.
- **`ptp-base.cpp`**: Parenthesize the delay-response condition so that both message types (3 and 9) require slave mode, resolving a `-Wparentheses` warning.
- **`ptp-base.cpp`, `ptp-base.h`, `l3ptp.*`**: Bound the slave's wait for the Delay_Req TX timestamp. Upstream ignores the send result and busy-waits with no timeout, so a failed send (e.g. link down) hangs the caller forever. `sendPTPMessage()` now returns whether the send worked; on failure, or after 1 ms without a timestamp, the exchange is skipped. The master-side `syncMessage()` still waits with no timeout.
- **`l3ptp.cpp`**: Replace the private three-argument `beginMulticast()` calls with `beginMulticastWithReuse()` and check the returned socket initialization status.

## Firmware build configuration

- Exclude `l2ptp.cpp` from compilation. We use UDP/IPv4 PTP exclusively and do not require QNEthernet's raw Ethernet frame API.
- Enable lwIP IGMP support and multicast group allocation for PTP multicast reception.
- Use the existing Teensy TimeLib implementation; no additional dependency is required.

## Optional development changes

- Round frequency corrections explicitly when passing them to the newer integer-valued `adjustFreq()` API.
- Enable upstream diagnostic logging during synchronization testing; disable it for normal operation.

These changes are intended to preserve the upstream synchronization algorithm. The delay-response condition is a minor behavior correction. Recheck the patches when updating either dependency.
