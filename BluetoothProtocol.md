# HC-05 Online Tuning Protocol

`UART_EXTEND` is the HC-05 link. The project configuration is 9600 baud, 8-N-1.
This link is binary only. Do not send the previous text `serial_printf` logs to it.

## Hardware

| HC-05 | MSPM0 |
| --- | --- |
| TXD | PA13 / UART3 RX |
| RXD | PA26 / UART3 TX |
| GND | GND |

The PC-side HC-05 must be connected through a USB-TTL adapter and appear as a
Windows COM port. Use the same 9600 baud rate on both HC-05 modules.

## Frame

All multi-byte values are little endian.

```text
AA 55 | type | sequence | payload_length | payload | CRC16-IBM low | high
```

CRC16-IBM covers `type`, `sequence`, `payload_length`, and `payload` only.

| Type | Meaning |
| --- | --- |
| `0x01` | Telemetry, sent at 10 Hz |
| `0x10` | PC command |
| `0x11` | ACK: protocol version, command, result |
| `0x12` | Current configuration response |

The car accepts only one pending command. It returns `BUSY` if a previous
command has not reached the safe control boundary yet.

## Windows Assistant

Run `tools\\BluetoothAssistant.exe`, select the PC USB-TTL COM port, and click
`Connect`. The Windows assistant automatically requests configuration, displays
decoded live telemetry, and records every frame to `bt_session.csv` next to the
application. It also writes the latest decoded state to `bt_live_state.json`.

The window offers buttons for `Get Config`, `Start`, `Stop`, base speed, line
PD, and turn geometry. The advanced field accepts `timing`, `filter`, and
`speedpid` parameter groups.

`save` and `load` currently return `UNSUPPORTED`. Flash persistence is not
enabled until a linker-reserved Flash page and a power-loss-safe record format
are validated for this exact board.

## Safety Rules

* `stop` is immediate and clears PID/state-machine runtime state.
* Base speed, line PD, and turn geometry can change only when stopped or in
  normal follow state `S0`. They are rejected during marked/forced turns.
* Turn timing, filters, and speed PID can change only while stopped.
* Line PD, turn geometry, turn timing, filter settings, and speed PID are each
  transmitted as atomic groups.
* Remote commands never set raw PWM, motor direction, state-machine state, or
  arbitrary memory.

## Telemetry

Each telemetry frame includes running state, `turn_state`, `turn_dir`, raw line
sensors, line position, base speed, speed difference, target speeds, encoder
speeds, PWM output, DMP yaw, raw `gyro_z`, and an IMU-valid flag.

`yaw` and `gyro_z` are diagnostic only. The line-following state machine is not
changed by IMU data. Before using yaw to diagnose turn direction, lift the car,
turn it left and right manually, and confirm the observed yaw sign.
