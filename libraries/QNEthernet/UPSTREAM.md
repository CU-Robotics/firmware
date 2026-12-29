# QNEthernet (vendored)

- Source: https://github.com/ssilverman/QNEthernet
- Branch: `ieee1588-2` (IEEE 1588 / PTP timestamping support; this branch is rebased upstream, so pin by SHA)
- Commit: `b9bc7435e836ad3a0c3562c9695bd57ceaa2fdc8` (2026-08-22, on top of 0.38.0-snapshot)

Only `src/` and `README.md` are copied, unmodified. lwIP and QNEthernet
configuration (TCP, DHCP, ICMP and IGMP turned off) is set with `-D` flags in
`QNETHERNET_DEFINES` in the top-level Makefile, not by editing files here.

To update: replace `src/` and `README.md` with the new upstream commit's copies
and update the SHA above.
