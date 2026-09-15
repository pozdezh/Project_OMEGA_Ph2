# Server discovery - exact behaviour

How an AMU or NMU finds the server's address, stated precisely enough to cite.
Every statement names the function that implements it. Behaviour is identical
on both device types unless a difference is called out.

**Trust model in one line:** discovery produces *candidate addresses* only.
Nothing it returns is trusted; the mutually authenticated DTLS 1.3 handshake is
the sole mechanism that selects a server, and only a server that completed that
handshake is ever written to the persistent cache.

---

## 1. When discovery runs, and when it does not

There are two paths into a connection. Which one is taken depends on
**in-memory** state that does not survive a reboot or process restart.

| Situation | What happens | mDNS query | UDP broadcast probe |
|---|---|---|---|
| Re-handshake during the same boot, against a server that already authenticated in this boot (session aged out, idle timeout, `reauth` flag) | Direct DTLS handshake to that address | **No** | **No** |
| That direct handshake fails | Full discovery round (section 2) | Yes | Yes |
| First connection after a boot or restart, even if a cached address exists on disk / in NVS | Full discovery round (section 2) | Yes | Yes |

Implementation:

- **AMU:** `network.ensure_session()` retries the current address directly only
  when the in-process flag `_server_established` is true; otherwise it calls
  `_try_candidates()`, which calls `server_discovery.find_servers()`.
- **NMU:** `ensureSession()` in `omega_net.cpp` connects directly when the
  RAM-only `omegaServer.valid` is true; otherwise, or if that attempt fails, it
  calls `omegaDiscoverCandidates()`.

Consequence: **a cached address does not skip discovery after a reboot.** It is
probed and placed first in the candidate list, but mDNS and the broadcast probe
still fire in the same round. Discovery is skipped only for reconnects to a
server already proven genuine during the current boot.

History: until 2026-08-26 the AMU connected to its configured address before
consulting the candidate list, so on a network where that address happened to
be correct, discovery never ran at all. It was caught by a packet capture of an
AMU restart showing a handshake with no mDNS query in front of it.

---

## 2. The discovery round

`find_servers()` (AMU) and `omegaDiscoverCandidates()` (NMU) build one ordered,
de-duplicated candidate list. **Every step runs; there is no early exit** - the
broadcast probe fires even when mDNS has already found the server.

| Order | Candidate source | Condition |
|---|---|---|
| 1 | Last confirmed address | Added only if it answers a unicast probe (section 4) |
| 2 | mDNS / DNS-SD | Every server found, sorted by `prio` ascending |
| 3 | UDP broadcast probe | First valid reply |
| 4 | Configured static address | If one is configured |
| 5 | Last confirmed address again | Added even if it did not answer in step 1 |

The caller then attempts a DTLS handshake against each candidate in order and
stops at the first that authenticates. That address is written to the cache.

The NMU list holds at most `OMEGA_MAX_CANDIDATES = 6` entries.

---

## 3. mDNS / DNS-SD

| Item | Value |
|---|---|
| Service type | `_omega._udp.local.` |
| Instance name | `smartageing._omega._udp.local.` |
| TXT records | `prio=10`, `role=primary`, `proto=dtls1.3` |
| Server side | `server/discovery.py`, python-zeroconf `register_service` |
| AMU client | python-zeroconf `ServiceBrowser`, timeout `MDNS_TIMEOUT_S = 3.0` s |
| NMU client | ESPmDNS `MDNS.queryService("omega", "udp")` |
| Priority when `prio` is absent | `DEFAULT_PRIORITY = 50` (AMU), `MDNS_DEFAULT_PRIORITY = 50` (NMU) |

**Why priority is published in TXT:** ESPmDNS cannot read the SRV record's
priority field, so the value is duplicated as a TXT key the NMU can read.
Candidates sort lowest-first, following the DNS SRV convention.

The NMU announces itself under `omega-nmu-<last 6 hex of MAC>`, because
`MDNS.begin()` also claims a hostname and identical names would collide
across a fleet.

---

## 4. The UDP probe protocol

A plain, unauthenticated UDP exchange. It carries nothing secret; its only
output is an address and port, which the handshake then has to prove.

| Item | Value |
|---|---|
| Port | `5001/udp` on the server (`DISCOVERY_PORT`) |
| Request | ASCII bytes `OMEGA_DISCOVER_V1` |
| Reply | Compact JSON `{"magic":"OMEGA_SERVER_V1","ip":"<addr>","port":<n>,"t":<unix s>}` |
| Server acceptance | Any datagram containing the request magic; read buffer 512 bytes |
| Reply `ip` | `primary_ipv4()`: source address of the interface the kernel would route towards `8.8.8.8` (no packet is sent) |

The same exchange is used two ways:

**Unicast probe to the cached address** (step 1). A cheap liveness check before
paying for a handshake (about 5 s on the NMU). AMU `probe_reachable()`, timeout
`PROBE_TIMEOUT_S = 2.0` s; NMU `probeReachable()`, timeout
`PROBE_TIMEOUT_MS = 1500` ms. Accepted if the reply contains
`OMEGA_SERVER_V1`.

**Broadcast probe** (step 3). The two device types address it differently:

| | AMU `discover_by_broadcast()` | NMU `discoverByBroadcast()` |
|---|---|---|
| Destination | **Limited broadcast `255.255.255.255`** (`SO_BROADCAST`) | **Directed subnet broadcast** from the interface netmask, `WiFi.broadcastIP()` |
| Fallback | none needed | If `broadcastIP()` returns `0.0.0.0`, `localIP()` with the last octet set to `255` (assumes a /24) |
| Timeout | `PROBE_TIMEOUT_S = 2.0` s | `DISCOVERY_TIMEOUT_MS = 2500` ms |
| Address taken from reply | JSON `ip` field; the sender's address only if `ip` is missing | **Sender's source address** (`udp.remoteIP()`); JSON `ip` ignored |
| Port taken from reply | JSON `port` | JSON `port` if it parses into 1-65535, else the default |

Why the NMU uses the directed form: the original code forced `.255` onto its
own address, which assumed a /24 and sent to the wrong address on any other
subnet size.

Neither form crosses a router in practice: limited broadcast is never
forwarded, and routers drop directed broadcasts by default. Both assume the
server is on the device's own layer-2 segment.

---

## 5. The cache

| | AMU | NMU |
|---|---|---|
| Storage | JSON file `~/.omega_server_cache.json`, written atomically | NVS namespace `omega`, keys `srv_ip`, `srv_port` |
| Written when | A handshake against that address completes (`confirm_server()`) | A handshake completes (`omegaCacheServer()`); skipped if unchanged, to spare flash wear |
| Erased when | **No candidate in a round authenticates**, including when all were merely unreachable (`forget_cached()` at the end of `_try_candidates()`) | **Never on failure.** Only overwritten by a server that authenticates |

**Known asymmetry.** The NMU stopped erasing its cache on failure after
FINDINGS #57 (2026-08-24): wiping the cached unicast address whenever nothing
authenticated turned a temporary outage into a lasting one, since the cached
address is the most reliable of the three methods. The AMU still erases on
total failure. It recovers through steps 2-4 on its next round, but it loses
step 1 for that round.

---

## 6. Network environments

| Network behaviour | mDNS | Broadcast probe | Unicast probe to cache | DTLS itself |
|---|---|---|---|---|
| Ordinary home / lab LAN | works | works | works | works |
| **Multicast filtered** (common: mDNS blocked, e.g. multicast suppression on managed Wi-Fi) | blocked | **works** | works | works |
| Broadcast also filtered, unicast allowed | blocked | blocked | **works** (if cached) | works |
| **Client / AP isolation** (typical guest or enterprise SSID) | blocked | blocked | blocked | **blocked** |
| Server on a different subnet | blocked | blocked | works (if cached) | works |

Broadcast cannot be removed from an IPv4 network entirely, because ARP and
DHCP depend on it. What a network can do is stop delivering it between
clients, which is client isolation. Under client isolation no discovery method
helps, because the telemetry session itself is device-to-device traffic. The
remedy there is network-side (an isolation exception, or a dedicated VLAN or
SSID for the fleet), not protocol-side.

The configured static address (step 4) is what reaches a server on another
subnet on first boot, since none of the automatic methods can.

---

## 7. Adversarial behaviour

A rogue host answering discovery on the LAN costs a device **one failed
handshake per round**: the rogue cannot present a certificate signed by the
fleet CA, so it is rejected and the next candidate is tried.

Before 2026-08-21 the cache was written as soon as an address answered a probe,
and consulted first on every recovery. Reproduced then with the real discovery
module against a fake responder: **5 of 5 recovery attempts returned the
rogue** while the genuine server was answering on the same LAN, a permanent
silent denial of service. The fix is the rule in the header: only an
authenticated handshake may write the cache.

Rejections are counted separately from unreachable candidates
(`network.rejected_servers`, NMU `rejectedServers`), so a dead link is never
reported as an authentication failure.

---

## 8. Evidence

Hardware, 2026-08-22, one NMU and one server on the same LAN, all three
methods returning the same server, de-duplicated to one candidate:

```
DISCOVERY: candidate 192.168.0.112:11400 (last confirmed, still answering)
DISCOVERY: mDNS candidate 192.168.0.112:11400 prio=10
DISCOVERY: broadcast found 192.168.0.112:11400
DTLS: session #1 up in 3802 ms (DTLSv1.3 / TLS_AES_128_GCM_SHA256)
```

Hardware, 2026-08-24 (FINDINGS #57): an NMU logged
`DISCOVERY: no server found by any method` for 40 minutes. The cause was
`WL_DISCONNECTED` - the board was not associated with the network at all - not
a discovery fault. `connectWiFi()` now waits for both `WL_CONNECTED` and a
non-zero `localIP()` (`WIFI_CONNECT_TIMEOUT_MS = 12000`), because a probe sent
before DHCP completes leaves on no interface and is silently lost.

---

## 9. Open points worth stating in a paper

- **Reply address on an offline LAN.** `primary_ipv4()` asks the kernel for the
  route towards `8.8.8.8`. On a network with no default route that lookup can
  fail, and the reply then carries `127.0.0.1`. The NMU is unaffected (it uses
  the reply's source address). The AMU would take `127.0.0.1` as a candidate,
  fail to reach it, and continue to the next one. Not observed; follows from
  the code.
- **Cache erasure asymmetry** between AMU and NMU (section 5).
- **No discovery across subnets** except the cached or configured address
  (section 6).
- **IPv4 only.** No IPv6 path exists in either client.
