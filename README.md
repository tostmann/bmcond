# bmcond — userspace radio transport for HomeMatic

`bmcond` (busmatic-concentrator) is a small userspace daemon that
connects a HomeMatic / HomeMatic-IP radio module to the programs that
use it.  It replaces the piVCCU kernel-driver chain (`hb_rf_usb_2.ko`,
`hb_rf_eth.ko`, `generic_raw_uart.ko`) with a process running entirely
in userspace.  There are three ways to use it:

| Programs behind `bmcond` | Options | For |
| --- | --- | --- |
| `multimacd` (then `rfd`, `HMIPServer`) | `--raw-uart` | the usual setup, only without the kernel drivers |
| `rfd` and `HMIPServer` | `--bidcos`, `--hmip` | classic HomeMatic and HomeMatic IP without `multimacd` and `eq3_char_loop` |
| `HMIPServer` | `--raw-uart --start-app` or `--hmip` | HomeMatic IP only |

The two ways without `multimacd` are the ones that are developed further,
and bugs will only be fixed there.

```
   ┌──────────┐    ┌───────┐    ┌─────────────────┐
   │ multimacd│───>│  PTY  │<───│ bmcond          │───>  EFM32 / CC1101
   │ (eq-3)   │    │ /dev/ │    │ libusb / UDP /  │      (HmIP-RFUSB,
   └──────────┘    │ raw-  │    │ TCP / UART      │       HB-RF-USB(2),
                   │ uart  │    └─────────────────┘       HB-RF-ETH,
                   └───────┘                              RPI-RF-MOD,
                                                          CULFW32,
                                                          HM-MOD-RPI-PCB)
```

Pure C, single binary, links against glibc, libusb-1.0 and libcjson.
No kernel-module dependency.

With `--raw-uart` the bytes between the transport and the PTY are passed
on unchanged.  `bmcond` speaks the module's protocol only to identify
the module, to update its firmware and, with `--start-app`, to keep its
application running.  The Mac-Layer (LLMAC, DUTY-cycle, CSMA-CA, AES,
retransmit) is owned by `multimacd`.  With `--bidcos` that layer is part
of `bmcond` itself.

## Why a separate transport process

The piVCCU/debmatic stack ships `hb_rf_usb_2` and `hb_rf_eth` as
DKMS kernel modules.  They expose `/dev/raw-uart` to userspace and
own the USB / Ethernet connection to the radio.  That works, but:

- DKMS rebuilds against every host-kernel update; a missed rebuild
  takes the radio offline.
- Only one connection per ETH-attached radio is possible — the kernel
  driver holds it exclusively, which makes diagnostics (sniffing,
  firmware updates) awkward.
- Inside containers the kernel driver still needs the right `.ko`
  files on the host plus `CAP_SYS_MODULE` to load them.

`bmcond` does all of this in userspace via libusb-direct, UDP or
TCP.  The result is the same `/dev/raw-uart` char device-shaped
interface that `multimacd` already knows how to open — only it's
a PTY symlink served by an unprivileged process.

## Supported radio modules

| Module | Transport | bmcond flag |
| --- | --- | --- |
| eQ-3 HmIP-RFUSB (`1b1f:c020`) | libusb-direct | `-U 1b1f:c020` |
| eQ-3 HmIP-RFUSB | CDC-UART via `cp210x` | `-t /dev/ttyUSB0` |
| HB-RF-USB v1 (FT232RL) + RPI-RF-MOD or HM-MOD-RPI-PCB | libusb-direct, CBUS3-reset | `-U 0403:6f70` |
| HB-RF-USB-2 (CP2102N) + RPI-RF-MOD | libusb-direct, GPIO.0-reset | `-U 10c4:8c07` |
| HM-MOD-RPI-PCB | Raspberry Pi UART | `-t /dev/ttyAMA0` |
| CULFW32 / HMUARTLGW-Dual | TCP | `-N host:port` |
| HB-RF-ETH (Alexander Reinert) | UDP (port 3008) | `-E host` |
| RFNetHM (HB-RF-ETH-compatible clone) | UDP (port 3008) | `-E host` |

`-U` opens only a device with exactly this ID; `lsusb` shows it.  For the
HB-RF-USB-2 `bmcond` also knows `10c4:8d81`, `10c4:8d91` and `10c4:8e4a`.

USB-side per-chip quirks (CP2102N vs FTDI; reset-pin number;
polarity; pulse duration) live in `transport_usb.c::usb_radio_quirks[]`.

## Build

```sh
apt install build-essential libc6-dev libusb-1.0-0-dev libcjson-dev
make concentrator        # → bin/busmatic-concentrator
make tools               # → bin/copro_diag, bin/hmip_probe, bin/eth_soak
```

## Run

The canonical use-case — local HmIP-RFUSB stick at the USB port —
needs no transport flag at all; libusb-direct on `1b1f:c020` is the
default:

```sh
busmatic-concentrator --raw-uart=/dev/raw-uart -H 001122 -S BMC0000001 -F 4.4.18 -C -v
```

For other adapters, pass the appropriate flag explicitly:

```sh
# HM-MOD-RPI-PCB on Pi's onboard UART
busmatic-concentrator -t /dev/ttyAMA0 --raw-uart=/dev/raw-uart
# RFNetHM box on the LAN
busmatic-concentrator -E 192.168.1.50 --raw-uart=/dev/raw-uart
# CULFW32 advertised via mDNS
busmatic-concentrator -N culfw32.local:2327 --raw-uart=/dev/raw-uart
```

`-h` shows the full option list.  `--raw-uart=PATH` (or `--bidcos` and
`--hmip`, see below) is mandatory: it tells `bmcond` where to symlink
the PTY slave so `multimacd` can open it as its `Coprocessor Device
Path`.  The path appears once the module is connected (with
`--start-app`: once its application is running), so a start script can
wait for it.

`-V` logs every byte, and with them the keys of your installation.  Do not
post such a log anywhere.

`-C` is optional; if set, `bmcond` writes
`/etc/config/rfd.conf` (so `rfd` finds the modulator) and
`/var/run/bmcd-config.json` (a status snapshot for the JSON API).
In an existing `rfd.conf` it replaces everything from the first
`[Interface N]` section on.  The file as it was before the first time is
kept as `rfd.conf.bmcd-pre`.

If the connection to the module is lost, `bmcond` opens it again by
itself, and `multimacd` can keep running.  After an HmIP-RFUSB has been
unplugged, however, restart `multimacd`: if the stick is in its
bootloader when it comes back, `multimacd` does not start its
application.

In a container, mount the whole `/dev/bus/usb` for a USB stick or adapter
instead of passing it with `--device` (`devices:` in Compose).  It gets a
new number, and with it a new node, whenever it is plugged in again or
its port has been switched off.  With `--device` a running container does
not see the new node, even if you pass the whole directory.  Note that
the mount gives the container access to all USB devices of the host:

```sh
docker run -v /dev/bus/usb:/dev/bus/usb --device-cgroup-rule 'c 189:* rmw' ...
```

In Compose these are `volumes:` and `device_cgroup_rules:`.

## rfd and HMIPServer without multimacd

```sh
busmatic-concentrator -E 192.168.1.50 --bidcos=/run/bidcos --hmip=/run/hmip
```

`bmcond` then does what `multimacd` did: it shares the module between the
two servers and does the timing-critical part of BidCoS for `rfd`.  It
repeats telegrams, acknowledges the devices, wakes them up, tells them
the time, and signs and checks signatures (AES).  Neither `multimacd`
nor its kernel module `eq3_char_loop` is needed.  Do not run `multimacd`
at the same time.

The module has to run the application for both protocols
(`DualCoPro_App`).  `bmcond` starts it.  An HM-MOD-RPI-PCB may still have
its original firmware, which cannot do this; see the next section for the
update.

- `rfd.conf`:

  ```
  [Interface 0]
  Type = CCU2
  ComPortFile = /run/bidcos
  AccessFile = /dev/null
  ResetFile = /dev/null
  ```

  together with `Improved Coprocessor Initialization = true` in the
  general part.  `-C` writes the `[Interface 0]` section, but without the
  last two lines; with this setting `rfd` does not need them.
- `HMIPServer`: `Adapter.1.Port=/run/hmip` and
  `-Dgnu.io.rxtx.SerialPorts=/run/hmip`.

Both paths appear when the module is ready.  One of the two options is
enough if only one of the servers is used.

If the installation ran with `multimacd` until now, start `rfd` with the
files it had (`Key File`, `Address File` and `Device Files Dir` in
`rfd.conf`).  The devices do not have to be paired again.

`rfd` tells its settings (own address, keys, devices) only once, when it
starts.  `bmcond` keeps them, so neither server has to be restarted after
an outage or a restart of the module.  If `bmcond` itself is restarted,
`rfd` and `HMIPServer` have to be restarted too.

While the module cannot be used, `rfd` still gets an answer to each of
its telegrams: they wait for the module for up to 3 seconds, a little
longer if it is just coming back, and are then reported as failed.
`bmcond` does not send them after that.  Only a telegram that was already
on its way when the connection stalled cannot be called back.  It is
reported as failed, but may still be transmitted once when the connection
works again.

If a device does not answer, `bmcond` goes on repeating the telegram for
almost three seconds.  `multimacd` stops after 1.1 seconds.  With that
timing a few commands were lost in my tests; `rfd` waits for four seconds
anyway.  In some cases there are only the usual four attempts, in
particular:

- The device has not answered at all the last time.  As soon as it is
  heard again, it gets the longer time again.
- `rfd` wakes the device up with a burst, as it does with the radiator
  thermostat HM-CC-RT-DN.  If such a device does not answer, `rfd` sends
  the telegram again with a burst, but only when `bmcond` has given up.
- The telegram carries a new key or belongs to a firmware update.

A module that stops answering is asked again for 15 seconds, because on
a bad network its answers may only be late.  After that it is reset, as
far as the transport can do that.

`HMIPServer` keeps the module busy twice for about 5 seconds, 1 and 10
seconds after it has set it up, even if no HomeMatic IP device is paired.
In my tests a BidCoS command then took up to 3.1 seconds.

### In separate containers

A PTY can only be used in the container that has opened it.  If `rfd` and
`HMIPServer` run in containers of their own, put `unix:` in front of the
path.  `bmcond` then opens a Unix socket there, which can be in a volume
that the containers share:

```sh
busmatic-concentrator -E 192.168.1.50 \
    --bidcos=unix:/run/bmcond/bidcos --hmip=unix:/run/bmcond/hmip
```

`rfd` and `HMIPServer` can only open a serial port, so a program has to
connect one to the socket in each of their containers.  `socat` can do
that.  Start it before the server; the path of the PTY is the one in the
server's configuration:

```sh
socat PTY,link=/run/bidcos,raw,echo=0,wait-slave UNIX-CONNECT:/run/bmcond/bidcos &
```

- The sockets appear when the module is ready, so start `socat` when the
  path is there.  They stay while the module is away.
- `socat` ends when `bmcond` ends.  The server has to be restarted then,
  as with a PTY: let its container end too, and have it restarted.
- `ComPortFile` in `rfd.conf` is the path of the PTY that `socat` makes.
  `-C` leaves `rfd.conf` as it is in this case.
- Each socket takes one client at a time.  The next one waits until the
  first has gone.
- Only a user who may write to the socket can connect.  `bmcond` creates it
  with its umask; with the usual 022 that is the same user, or root.
- A socket left over from a `bmcond` that was killed is removed at the
  start.  If somebody is still listening on it, or if there is any other
  file, `bmcond` says so and ends.

### What has been tested

At an HM-MOD-RPI-PCB in an HB-RF-USB on a Raspberry Pi 5, with a BidCoS
switching plug (HM-LC-Sw1-Pl-2), `rfd` 2.7.2 and `HMIPServer` 1.5.3 on
one `bmcond`, without root rights:

- One night, nine hours, with a signed command every 13 seconds, and in
  turn a reset of the module or a USB reset of the adapter every 20
  minutes, followed by 25 seconds with a command every 0.7 seconds: none
  of the 3,380 commands was lost.  The slowest took 3.1 seconds, the
  median was 0.4 seconds.  Others were using the same channel, and a
  wideband receiver recorded it: apart from the commands at the 27
  disturbances, 129 needed more than one attempt, and in 117 of these
  cases it was only other transmissions on the channel that made that
  necessary.  For the first four hours everything ran in one container
  and with an earlier build, after that in three containers, connected
  through the sockets and `socat`.
- 50 of 50 commands without and 50 of 50 with a signature, and 20 of 20
  messages that the plug sent by itself.
- With the module unable to hear the plug for 0.3 to 2.4 seconds: 36 of 36
  commands got through, and none of 6 at 2.7 seconds.  With 2026.12.2 it
  was all of them up to 0.9 seconds, and none from 1.2 seconds on.
- 80 USB resets of the adapter by another program: the module was ready
  again after 2.3 to 3.5 seconds.
- Each of the three containers restarted once: after at most 4.1 seconds
  the plug had switched again, after at most 10.1 seconds `HMIPServer` was
  connected again.  When `bmcond` had been killed, both servers were back
  after 9.5 seconds.  Nobody had to help.

A user reports that 26 HomeMatic IP devices work with `--hmip` of 2026.12.2
at the same type of module ([report](https://github.com/rootless-stack/openccu-lite/issues/6#issuecomment-8235752903)).

I have tested one myself, a radiator thermostat (HmIP-eTRV-C), with
`HMIPServer` 1.5.3 on `bmcond --hmip` at the module in the HB-RF-USB:

- Pairing it, and 12 of 12 commands while nothing was disturbed.
- Four resets of the module and seven USB resets of the adapter, each
  followed by a command as soon as the module was set up again, and by one
  or two more: 30 of 30.  With 2026.12.3 `HMIPServer` reported the first
  one as failed after each of eight resets.  With 2026.12.4 it took 12 to
  15 seconds if the reset had cut off the telegram that `HMIPServer` sends
  by itself ten seconds after the setup, otherwise at most 2.2 seconds.
- Together with `rfd` and the switching plug, commands to both at the same
  time, also during a reset of the module and a USB reset: 134 of 134
  signed commands to the plug and 27 of 27 to the thermostat.  One of these
  27 was reported as failed although the thermostat had got it, because it
  came before `HMIPServer` had set the module up again.  While the module
  was busy with the thermostat, a command to the plug took up to 2.4
  seconds instead of 0.4.

`HMIPServer` alone on `bmcond --hmip`, at the same module and with
2026.12.2: after 21 disturbances it had set the module up again by itself
every time, within 1.4 seconds after a reset or a standstill of the
module, 3.1 seconds after a USB reset, 4.4 seconds after the USB port had
been switched on again, and 9 seconds after a restart of the container.

At an HmIP-RFUSB, also with 2026.12.2 and with a small test program in
place of `HMIPServer`: `bmcond --hmip` started the stick from its
bootloader.  After each of 43 USB resets, and after its USB port had been
switched off for 2 and for 8 seconds, the stick answered again within 3.2
seconds.

At the same type of module on an HB-RF-ETH box, with an earlier build and
without a paired device: the module could be used again about 2 seconds
after a network outage of 20 seconds had ended, and about 15 seconds
after the box had been switched on again.  Neither server had to be
restarted.

Against a simulated module:

- `bmcond` and the original `multimacd` got the same input in 204 cases,
  100 of them random sequences, and what they sent to the module and to
  `rfd` was compared.  In 141 cases it was the same.  In the other 63
  `bmcond` does something differently on purpose, or up to 0.1 seconds
  later.  Two examples: it goes on repeating for longer, and if the answer
  to a signed telegram is lost and the device repeats the telegram,
  `bmcond` answers again.
- Three months of recorded traffic of a real installation were replayed.
  99 % of the 88,618 transmissions were the same, to the byte and in
  time.  The others are intended differences, or something is missing in
  the recording.  `bmcond` also sent 1,448 transmissions that `multimacd`
  had not sent, nearly all of them to devices that had repeated a signed
  telegram because they had not heard the answer.  In 21 cases
  `multimacd` had answered a device only after it had repeated its
  telegram; `bmcond` answers at once.
- The real `rfd` ran on `bmcond`: pairing, switching, signed commands with
  the factory key and with a new one, restarts of the module and of `rfd`.
- The real `rfd` and `HMIPServer` ran on one `bmcond` at the same time:
  pairing, switching, signed commands, restarts of the module, and
  outages.
- The same with the three programs in three containers, connected through
  the sockets and `socat`, in Docker and in Podman 5.4.2 without root
  rights.  Each container was also restarted and killed.
- An installation of `rfd` was moved from `multimacd` to `bmcond` and
  back, with the factory key and with a key of its own.  Signed commands
  worked at once, without pairing the device again.
- Five stalls of a real network link were replayed with their original
  timing, while a stand-in for `rfd` was sending.

Not tested yet: `rfd` and `HMIPServer` at an HmIP-RFUSB, HB-RF-USB-2 or
RPI-RF-MOD with these options, other BidCoS devices, in particular
battery-powered ones, and firmware updates of BidCoS devices.

## HMIPServer without multimacd

For an installation with HomeMatic IP devices only, `HMIPServer` can
open the PTY itself.  `multimacd` and its kernel module `eq3_char_loop`
are not needed then, and neither process needs root or a capability if
the module is attached through the network.

**If the module is already in use, make a backup of the old installation
and stop it first.**  When `HMIPServer` starts, it sets its own radio
address in the module and removes the devices it does not know from the
module's list (seen with `HMIPServer` 1.5.3 at a simulated module).  With
an empty data directory it knows none.

```sh
busmatic-concentrator -E 192.168.1.50 --raw-uart=/run/raw-uart --start-app
```

`HMIPServer` cannot get an HM-MOD-RPI-PCB out of its bootloader;
`multimacd` normally does that.  `--start-app` makes `bmcond` do it.
In `HMIPServer`'s configuration set `Adapter.1.Port=/run/raw-uart`,
and start Java with `-Dgnu.io.rxtx.SerialPorts=/run/raw-uart`.

`--hmip=/run/raw-uart` can be used instead of these two options.
`bmcond` then also notices when the module has stopped answering, and
resets it.  I have tested this way with one HomeMatic IP device, and a
user [reports][hmip] that 26 of them work.

The module needs a firmware that knows HomeMatic IP, `DualCoPro_App`.
An HM-MOD-RPI-PCB may still have its original one, `Co_CPU_App`, which
knows BidCoS only and never answers `HMIPServer`.  With `--start-app`,
`bmcond` says so in its log and in `GET /api/ready`, and the path does
not appear until the module has been updated.  `bmcond` can do that
itself where it is able to reset the module: on an HB-RF-ETH box or an
HB-RF-USB stick (tested on an HB-RF-ETH box).  The image has to be in
`/firmware/HM-MOD-UART/`:

```sh
curl http://127.0.0.1:9126/api/firmware/flash \
     -d '{"image_path": "/firmware/HM-MOD-UART/dualcopro_si1002_update_blhm.eq3"}'
```

On a plain UART (`-t`) or a TCP connection (`-N`) `bmcond` cannot reset
the module and refuses the update while `Co_CPU_App` is running.  Update
the module by other means there.

If `HMIPServer` reports `LOCAL_ADAPTER_NO_SUCH_PORT` although the path
exists, look at these first:

- `/tmp` is mounted `noexec`, which is the default for a tmpfs in
  Docker.  `HMIPServer` unpacks its serial library there and cannot load
  it.  Keep the library elsewhere and pass
  `-DlibNRJavaSerial.userlib=/path/to/libNRJavaSerial.so`.
- `/var/lock` does not exist.  The log then also says `could not find
  lock directory`.
- `/var/lock` still contains the lock file of an earlier `HMIPServer`,
  `LCK..raw-uart`, and there is a process again with the number in it.
  That happens if the directory outlives the container.  Delete the file
  before the start.

### When the connection to the module fails

The PTY stays open, and `HMIPServer` goes on reporting its interface as
connected.  Watch `GET /api/ready` instead (see below).  Commands sent
during the outage are dropped, not delivered late.  A command that comes
before `HMIPServer` has set the module up again can fail as well, even if
the device gets it; in my tests that was up to about two seconds after a
reset.  `HMIPServer` reports such a command as failed after 15 seconds and
sends nothing else until then.  After the reconnect `bmcond` looks at the
module:

- If the module has been restarted (power loss, restart of the
  HB-RF-ETH box), `bmcond` starts its application and passes the
  module's start message on.  `HMIPServer` then sets the module up
  again without being restarted.
- If only the network to an HB-RF-ETH box was down, the module has kept
  running, and both are left alone.
- After any other interruption, such as an unplugged USB stick or a
  closed TCP connection, `bmcond` cannot tell what has happened to the
  module.  `HMIPServer` then sets it up again as well.
- If `HMIPServer` was just setting the module up, `bmcond` makes it
  begin again.  It does not give up waiting for the lost answer by
  itself.

`HMIPServer` can also stop while it sets the module up although the
connection is fine: if a single answer is lost, or if it sends another
command of its own at the wrong moment.  HomeMatic IP then does not work
until the module is started the next time.  At the end it tells the module
which devices it knows, and a lost answer there can leave one of them out.
With `--start-app` or `--hmip`, `bmcond` notices both and makes
`HMIPServer` begin again, at the latest about 13 seconds after the last
of these commands.  If that has not helped five times, the pauses get
longer.  If the log of `bmcond` keeps saying `has not finished setting
the module up`, restart `HMIPServer`.

On a heavily overloaded host `bmcond` can miss that `HMIPServer` has
stopped, if `HMIPServer` takes more than about half a second to read an
answer from the module.  The log of `bmcond` does not show it then, and
HomeMatic IP does not work until `HMIPServer` or the module is restarted.
`HMIPServer` 1.5.3 needed up to 0.1 s on a Raspberry Pi 5, and up to 0.7 s
on a busy x86 computer when it was limited to 0.15 of a processor core.

If `bmcond` itself is restarted, `HMIPServer` has to be restarted too,
because its end of the PTY is gone.

### What has been tested

Pairing a HomeMatic IP device this way worked with an HM-MOD-RPI-PCB on
an HB-RF-ETH box and with an HmIP-RFUSB (`bmcond` 2026.9.1, which had no
`--start-app`; `-C` starts the module once).  Outages have been tested
with the real `HMIPServer`, versions 1.3.3 and 1.5.3 (which needs Java
21), against a simulated box and module, and with 1.5.3 also at an
HM-MOD-RPI-PCB on an HB-RF-ETH box: 20 seconds without network did not
disturb `HMIPServer`, and about 14 seconds after a restart of the box it
had set the module up again (14 to 15 in six runs on an x86-64 computer,
14 in three runs on a Raspberry Pi 5).

`HMIPServer` 1.5.3 and `bmcond` 2026.12.1 then ran at the same module for
nine hours without a break, on the x86-64 computer and without a paired
device.  None of 14 network outages of 2 or 20 seconds disturbed
`HMIPServer`.  After five of seven restarts of the box it had set the
module up again after 14 to 15 seconds.  The other two times it took 27
and 28 seconds: a command of its own had stopped `HMIPServer` during the
setup, as described above, and `bmcond` made it begin again.  The memory
used by `bmcond` did not grow.

The original `multimacd`, without `--start-app`, has been tested at this
module too.  The module answered it again about 2 seconds after a network
outage of 20 seconds, and about 12 seconds after a restart of the box.

An HmIP-RFUSB (firmware 4.4.18) has been tested with `multimacd`, and
with a small test client in place of `HMIPServer`.  After a USB reset,
and after its USB port had been switched off for 2 and for 8 seconds,
with `--start-app` it could be used again within 1 to 4 seconds, also
when it came back in its bootloader.

An HM-MOD-RPI-PCB in an HB-RF-USB v1 has been tested with `HMIPServer`
1.5.3 and `--start-app` on a Raspberry Pi 5, without a paired device:
directly (`-U 0403:6f70`), and as a serial port (`-t`; the kernel driver
`ftdi_sio` does not know this ID and had to be told).  `HMIPServer` had
set the module up again 3 to 5 seconds after a reset of the module or of
the adapter, and after the USB port had been switched off for 2 and for 8
seconds.  The original `multimacd`, without `--start-app`, has been tested
at this adapter too.  The module answered it again 2 to 3 seconds after a
USB reset, and after the port had been switched off.

With 2026.12.4, `--start-app` and a radiator thermostat (HmIP-eTRV-C) at
this adapter, a command given as soon as the module was set up again
arrived after each of eight resets of the module or of the adapter.  With
2026.12.3 `HMIPServer` reported it as failed after each of four.  Of 24
other commands one was lost: the module gave it up after 1.3 seconds.

A module on the GPIO pins of a Raspberry Pi is used with `-t`, too.  This
has not been tested here with `HMIPServer`, but there is a
[report from a user][gpio] that it works.

[gpio]: https://github.com/rootless-stack/openccu-lite/issues/6#issuecomment-8187290813
[hmip]: https://github.com/rootless-stack/openccu-lite/issues/6#issuecomment-8235752903

Up to version 2026.12.2, `bmcond` was not able to reset the module in an
HB-RF-USB-2.  2026.12.3 sends the reset in the form the chip takes.  I do
not have such an adapter, so I could only test it with a simulated one.
If the module is not found after the update, unplug the adapter once, go
back to 2026.12.2 and please open an issue.

Not tested yet: more than nine hours without a break, a real HB-RF-USB-2,
RPI-RF-MOD, `HMIPServer` with `--start-app` at an HmIP-RFUSB, pairing
with `--start-app`, and `HMIPServer` in Podman at a real module.

With `-U`, a normal user needs write access to the device node of the
stick or adapter, or else `bmcond` reports `not found / no permission`.
In the tests with `HMIPServer` at an HB-RF-USB this udev rule was enough,
with the user in the group `plugdev` (in a container: `--group-add` with
the number of the group):

```
SUBSYSTEM=="usb", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6f70", GROUP="plugdev", MODE="0660"
```

At an HmIP-RFUSB `bmcond` has run as root and as a normal user whose group
may write to the device node.  This rule has not been tried there.

## JSON status API

`bmcond` serves a small HTTP+JSON admin surface on port 9126 — useful
for a WebUI, ops scripts, container health checks or curl-based smoke
tests.

**There is no login.**  Whoever can reach the port can change the
configuration and update the module's firmware.  `bmcond` therefore
listens on `127.0.0.1` only.  To open it, set the address in the
environment, e.g. `BMCOND_API_BIND=0.0.0.0`.  (Up to version 2026.9.1
it listened on all addresses.)  `BMCOND_API_PORT` sets another port; 0
switches the API off.

| Endpoint | What |
| --- | --- |
| `GET /api/health` | liveness probe: the process is running, nothing more |
| `GET /api/ready` | 200 if the connection to the module is up (with `--start-app`, `--bidcos` or `--hmip`: and its application is running), 503 if not |
| `GET /api/status` | version, uptime, config-snapshot, `link` (same as `/api/ready`) |
| `GET /api/effective` | merged runtime view (sources + slots + claim/verified caps) |
| `GET /api/discover` | USB enumerate + mDNS scan for advertised radios |
| `GET /api/sources` | `bmcond.sources.json` content |
| `PUT /api/sources` | replace whole sources doc |
| `GET /api/slots` | current `slots.{bidcos,hmip}` assignment |
| `POST /api/reload` | request a clean restart (writes marker, exits) |
| `GET /api/firmware/inventory` | scan `/firmware/<HW>/*.eq3` |
| `POST /api/firmware/flash` | flash an `.eq3` to the radio (sync) |
| `GET /api/log/tail` | recent log lines |

`GET /api/ready` answers in both cases with the state of the connection:

```json
{"state":"down","for_s":7.2,"reason":"the box does not answer","client":true,
 "module":"DualCoPro_App","module_starts":1,"losses":1,"last_rx_s":12.3,
 "unanswered_s":null,"rx_bytes":232,"tx_bytes":101,"rx_discarded":0,"tx_discarded":8}
```

| Field | Meaning |
| --- | --- |
| `state` | `up`, `down` (lost, reconnecting), `connecting` (not connected yet since the start) or `starting` (connected, but the module cannot be used yet) |
| `for_s` | how long it has been in this state |
| `reason` | why it is not `up` |
| `client` | somebody has the PTY open.  With `--bidcos` and `--hmip` there are also `bidcos_client` and `hmip_client` |
| `module` | the last identification of the module, `module_starts` how often `bmcond` has started its application |
| `losses` | how often the connection was lost |
| `last_rx_s` | time since the module last sent something |
| `unanswered_s` | time since the oldest command after which nothing came back.  A module that works answers every command; a value that keeps growing means it no longer reacts.  With `--bidcos` or `--hmip`, `state` changes after 3 seconds, because `bmcond` then sees to the module itself |
| `rx_bytes`, `tx_bytes` | from and to the module; `rx_discarded` while no client was there, `tx_discarded` while the module could not be reached |

A lost HB-RF-ETH box is noticed after 5 seconds, a TCP peer that
vanishes without closing the connection after about 25 seconds, a closed
TCP connection, an unplugged USB stick or a USB reset at once.  With
`--bidcos` or `--hmip`, silence is noticed 3 seconds after the next
command, whatever its cause, and `bmcond` itself sends a command every 10
seconds.
`bmcond` looks for a missing stick every 2 seconds, and it calls a TCP
server again after 1, 2, 4 … 30 seconds.

See `docs/sources_schema.md` for the persisted-source format.

## Tools

Standalone CLIs in `bin/` after `make tools`:

- `copro_diag` — radio inventory, FW probe, `.eq3` flash.  Speaks all
  the transports `bmcond` does (`copro_diag eth=host:3008 --flash file.eq3`).
- `hmip_probe` — HmIP-capability differential probe (which dst-layer
  + cmd-id pairs a given firmware accepts).
- `eth_soak` — liveness soak for `transport_eth` / `transport_rfnethm`.

## Where this is used

Paired with debmatic on a Raspberry Pi: drop the piVCCU DKMS modules,
point `multimacd.conf`'s `Coprocessor Device Path` at `bmcond`'s PTY
symlink, done.

## Layout

```
concentrator.c        main(); arg-parsing; PTY+transport wiring
port.[ch]             A PTY that stands in for the module's serial device
direct.[ch]           --bidcos/--hmip: one module, two servers
bidcos_mac.[ch]       The BidCoS MAC layer rfd expects from its module
aes128.[ch]           AES-128 for the signatures
hmip_setup.[ch]       Does HMIPServer get through with setting the module up?
linkstate.[ch]        State of the connection to the module (/api/ready)
api.[ch]              JSON status API on port 9126
sources.[ch]          bmcond.sources.json persistence (cJSON)
confgen.[ch]          -C: writes rfd.conf + /var/run/bmcd-config.json
backend.[ch]          Backend abstraction
hardware.[ch]         hw_identify(): /sys/bus/usb-serial probing
radio.[ch]            Radio module interface
radio_dualcopro.[ch]  Boot-to-App handshake (hw identification)
radio_id.h            Identity-snapshot type (HMID/serial/firmware/sgtin)
copro_query.[ch]      Co-CPU update protocol (SGTIN/FW probe, .eq3 flash)
eq3_image.[ch]        .eq3 firmware-image parser (per-chunk LEN+CRC)
frame.[ch]            DualCoPro wrapper codec (used by copro_query / eq3_image)
transport.h           Transport vtable
transport_uart.c      Local UART
transport_tcp.c       TCP connect (CULFW32 mDNS-discovery)
transport_usb.c       libusb-direct, per-VID:PID quirks
transport_eth.c       HB-RF-ETH UDP transport
transport_rfnethm.c   RFNetHM (HB-RF-ETH-compatible clone) UDP transport
tools/copro_diag.c    radio inventory + .eq3 flash CLI
tools/hmip_probe.c    HmIP capability-differential probe
tools/eth_soak.c      transport_eth liveness soak
docs/                 sources_schema.md + sources.example.json
```

## License

GPL-2.0-or-later — see `LICENSE`, full text in `COPYING`.

## Author

Dirk Tostmann ([@tostmann](https://github.com/tostmann)).
