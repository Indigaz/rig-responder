# rig-responder

Bench test-target firmware for the two-board ESP32-S3 validation rig that
drives [bitpirate-mcp](https://github.com/Indigaz/bitpirate-mcp) end-to-end.
Board **B** of the rig: board A runs the
[ESP32-Bit-Pirate](https://github.com/geo-tp/ESP32-Bit-Pirate) firmware and
this firmware plays the target - the I2C slave its master tools probe, the
1-Wire DS18B20 its temperature tools read, the UART peer its console driver
talks to, the GPIO mirror its drive tests witness, (since v1.23) the Wi-Fi
access point its station tools join, and (since v1.25) the SPI slave its
master tools transfer against.

Every behavior is a *known-answer* target: the protocol battery in
bitpirate-mcp derives each checked value from a write this firmware made
observable, so a passing battery means the whole agent -> MCP -> firmware ->
wire -> firmware chain is byte-exact.

## Hardware

| | |
|---|---|
| Board | ESP32-S3 DevKitC-1 (`esp32-s3-devkitc-1`, 4 MB flash, 240 MHz) |
| Console | CH340 USB-serial, 115200 8N1 (`/dev/ttyACM0` on Linux) |
| Framework | PlatformIO, pioarduino `platform-espressif32` 55.03.37 |

Cross-connects to board A (XIAO ESP32S3), all verified conducting:

| Function | B pin | A pin |
|---|---|---|
| I2C SDA | GPIO8 | GPIO5 (A5) |
| I2C SCL | GPIO9 | GPIO6 (A6) |
| 1-Wire DQ | GPIO11 | GPIO9 (A9) |
| GPIO mirror in | GPIO10 | GPIO4 (A4) |
| GPIO mirror out / square / UART1 TX | GPIO15 | GPIO44 (D7) |
| UART1 RX | GPIO4 | GPIO43 (D6) |
| SPI SCK | GPIO12 | GPIO7 (D8) |
| SPI MISO | GPIO13 | GPIO8 (D9) |
| SPI MOSI | GPIO11 | GPIO9 (D10) - shared wire with 1-Wire DQ |
| SPI CS | GPIO10 | GPIO4 (D3) - shared wire with mirror-in |

The rig wiring diagram's SPI rows are **active since v1.25**: the
console-activated SPI-slave role (`SPI on`/`SPI off`) serves them. Because
GPIO11 (shared with 1-Wire DQ) and GPIO10 (shared with mirror-in) cannot be
remapped, the role is **mutually exclusive** with those two: `SPI on`
suspends them, `SPI off` restores them (see below). The old always-on
`spi-slave` prototype firmware is retired.

## Firmware roles

- **I2C slave @ 0x50** - register model the battery's master tools read/write.
- **I2C master** - bounded `IWRITE`/`IREAD` console commands drive real
  transactions on the bus (v1.17).
- **1-Wire DS18B20 emulator** - open-drain slave on GPIO11 with a
  scratchpad/RAM model. Since v1.22 the bit timing is sampled by *duration*
  in an ISR, so main-loop lateness no longer corrupts bits; `DQPROBE`/`WFDUMP`
  expose raw DQ waveforms with microsecond offsets for timing forensics.
- **UART peer** - UART1 echo/PONG responder (pin 15 TX, pin 4 RX).
- **GPIO mirror** - GPIO10 input (pull-up) mirrored to GPIO15 output; the
  witness A's drive tests read back.
- **1 kHz square wave** - `SQUARE` drives GPIO15 for scope/measure steps.
- **Wiring audit** - `AUDIT` liveness-probes the cross-connects.
- **RIGAP Wi-Fi softAP** (v1.23/v1.24) - see below.
- **SPI slave** (v1.25) - console-activated FSPI slave on CS=10 / SCK=12 /
  MISO=13 / MOSI=11, SPI_MODE0; serves the RDID preset protocol the battery's
  spi tier and the bidirectional gauntlet transfer against. See below.

## Console commands

Line-based, 115200 baud; one command per line.

| Command | Effect |
|---|---|
| `SQUARE` | 1 kHz square wave on GPIO15 (ends UART1) |
| `STOP` | square off, GPIO15 low, UART1 restored |
| `UART` | release GPIO mirror - pin 15 back to UART1 TX |
| `GPIO` | mirror mode: GPIO10 in -> GPIO15 out |
| `AUDIT [secs]` | wiring-audit liveness probe, 1-30 s (default 3) |
| `MEASURE <pin> [ms]` | bounded edge/duty sampler, 100-5000 ms (default 2000) |
| `IWRITE <addr> <b1..b8>` | bounded I2C master write |
| `IREAD <addr> <n>` | bounded I2C master read |
| `DQPROBE [us]` | Core-1 DQ waveform capture, 100-500000 us (default 20000) |
| `WFDUMP` | print the captured DQ waveform (one transition per line) |
| `RIGAP on <ssid> <pass>` | start the bench-uplink softAP (below) |
| `RIGAP off` | tear it down |
| `SPI on` | activate the SPI-slave role (suspends 1-Wire + mirror-in) |
| `SPI off` | deactivate it; 1-Wire + mirror-in are restored |

## RIGAP - Wi-Fi bench uplink (v1.23/v1.24)

`RIGAP on <ssid> <pass>` brings up a WPA2 softAP so board A's station can
join B for credential-free uplink tests (bitpirate-mcp battery steps r4/r5):

- **SSID/password**: caller-chosen; the battery uses a throwaway password
  (`secrets.token_urlsafe`, 8-63 chars) generated per run. The password is
  **never echoed** - the confirm line carries `ssid`, `ip` and free heap only:
  `RIGAP: on ssid=RIG-UPLINK ip=192.168.5.1 heap=220932`.
- **Fixed subnet 192.168.5.0/24** (gateway 192.168.5.1, `WiFi.softAPConfig`
  before `softAP`). This is deliberate (v1.24, fix "D5"): board A's own AP
  runs at the firmware default 192.168.4.1 and leaves a poisoned
  192.168.4.0/24 lwIP route behind after `ap stop` (the "ghost" - joins and
  DHCP still work, unicast ICMP dies). A separate subnet makes the ghost
  unable to touch the uplink regardless of A's session state.
- Console line cap is 63 chars: `RIGAP on ` + ssid + pass must fit (the
  battery fixture uses a 36-char line).
- `RIGAP off` disconnects and returns the radio to `WIFI_OFF` (`RIGAP: off`).
  A benign `wifi_init_default: netstack cb reg failed` log line may appear on
  teardown - harmless.

## SPI slave role (v1.25)

`SPI on` arms an FSPI slave (hideakitai/ESP32SPISlave 0.6.9, SPI2) and prints
`SPI: on cs=10 sck=12 miso=13 mosi=11`; `SPI off` tears it down (`SPI: off`).
Boot state is dormant - the role is never active unless asked.

- **Protocol**: 4-byte words, SPI_MODE0, queue depth 1. The master sends a
  command word; the slave answers **in the same word** (1-round lag): it emits
  the response preset computed from the *previous* command. `0x9F` (RDID)
  presets `12 34 56`; anything else presets zeros. tx[0] is always `0xFF`
  (command phase). Repeat a command to read its response.
- **Mutual exclusion**: SPI MOSI = GPIO11 (shared with 1-Wire DQ) and SPI CS =
  GPIO10 (shared with mirror-in) are fixed by the wiring, so `SPI on`
  suspends the 1-Wire ISR and the mirror-in (restoring UART1 first if the
  mirror was active); `SPI off` restores both to their post-boot state.
- **Service model**: background arming - every loop cycle harvests completed
  transactions and re-arms (`queue` + `trigger(500 ms)`), so `loop()` never
  blocks on SPI and `SPI off` stays responsive. 20 ms settles around
  begin()/end() cover the library task's queue-creation/teardown races.
- **Validation**: bitpirate-mcp battery spi tier (x1-x9: role fixtures,
  open/config/transfer/close, the deterministic RDID proof, and a 1-Wire
  presence regression after teardown) and the bidirectional gauntlet's
  b-spi-on/b-spi-off steps. No per-word logging (console-spam discipline).

## Build & flash

```bash
pio run -e rig-responder                          # build
pio run -e rig-responder -t upload \
      --upload-port /dev/ttyACM0                  # flash (CH340)
```

Boot banner: `RIG-RESPONDER v1.25 up`.

## Integration

Target side of `scripts/protocol_battery.py` in
[bitpirate-mcp](https://github.com/Indigaz/bitpirate-mcp) - 113 steps
(console 31 + radio 12 + mcp 61 + spi 9) across the two boards. Latest
validated run (2026-12-07): **113/113, 0 known, exit 0**; the r4/r5 ladder
joins this firmware's RIGAP softAP and pings the gateway (3/3, 0% loss, 4 ms
median), and the spi tier transfers RDID over this firmware's SPI-slave role.

## Safety notes

Bench-only firmware: the console has **no authentication** - anyone with the
USB serial port can drive every role above. RIGAP passwords are throwaway per
session and never persisted. The SPI role answers with a fixed public preset
(RDID `12 34 56`) - no secrets, no real flash attached. Not intended for
production use.

## Credits

See [CONTRIBUTORS.md](CONTRIBUTORS.md): Christian Brooks (Indigaz) - hardware,
goals, review; Hermes Agent (Nous Research) - design and implementation.