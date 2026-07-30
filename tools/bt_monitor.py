#!/usr/bin/env python3
"""HC-05 monitor for the ModuleTesting binary UART protocol.

Install once on the PC: python -m pip install pyserial
Example: python tools/bt_monitor.py --port COM6 --log run.csv
"""
import argparse
import csv
import struct
import sys
import threading
import time

import serial

SOF = b"\xAA\x55"
PACKET_TELEMETRY = 0x01
PACKET_COMMAND = 0x10
PACKET_ACK = 0x11
PACKET_CONFIG = 0x12

CMD = {
    "ping": 0x01, "start": 0x02, "stop": 0x03, "get": 0x04,
    "base": 0x10, "line": 0x11, "turn": 0x12, "timing": 0x13,
    "filter": 0x14, "speedpid": 0x15, "save": 0x20, "load": 0x21,
}
RESULT = {
    0: "OK", 1: "BAD_LENGTH", 2: "BAD_RANGE", 3: "UNSAFE",
    4: "UNSUPPORTED", 5: "BUSY",
}


def crc16_ibm(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def frame(packet_type, sequence, payload):
    header = bytes((packet_type, sequence, len(payload)))
    return SOF + header + payload + struct.pack("<H", crc16_ibm(header + payload))


class FrameParser:
    def __init__(self):
        self.buffer = bytearray()

    def feed(self, data):
        self.buffer.extend(data)
        frames = []
        while True:
            start = self.buffer.find(SOF)
            if start < 0:
                self.buffer[:] = self.buffer[-1:] if self.buffer.endswith(SOF[:1]) else b""
                break
            if start:
                del self.buffer[:start]
            if len(self.buffer) < 7:
                break
            length = self.buffer[4]
            total = 7 + length
            if len(self.buffer) < total:
                break
            candidate = bytes(self.buffer[:total])
            body = candidate[2:-2]
            received_crc = struct.unpack_from("<H", candidate, total - 2)[0]
            del self.buffer[:total]
            if crc16_ibm(body) == received_crc:
                frames.append((candidate[2], candidate[3], candidate[5:-2]))
        return frames


class Monitor:
    def __init__(self, port, baud, log_path):
        self.port = serial.Serial(port, baudrate=baud, timeout=0.05)
        self.sequence = 0
        self.lock = threading.Lock()
        self.alive = True
        self.parser = FrameParser()
        self.log_file = open(log_path, "w", newline="") if log_path else None
        self.writer = None
        self.thread = threading.Thread(target=self.receive_loop, daemon=True)
        self.thread.start()

    def close(self):
        self.alive = False
        self.thread.join(timeout=0.5)
        self.port.close()
        if self.log_file:
            self.log_file.close()

    def send(self, command, payload=b""):
        with self.lock:
            self.sequence = (self.sequence + 1) & 0xFF
            sequence = self.sequence
            self.port.write(frame(PACKET_COMMAND, sequence, bytes((command,)) + payload))
        return sequence

    def receive_loop(self):
        while self.alive:
            data = self.port.read(64)
            if not data:
                continue
            for packet_type, sequence, payload in self.parser.feed(data):
                if packet_type == PACKET_TELEMETRY:
                    self.print_telemetry(payload)
                elif packet_type == PACKET_ACK and len(payload) == 3:
                    print("ACK seq=%d cmd=0x%02X %s" %
                          (sequence, payload[1], RESULT.get(payload[2], "UNKNOWN")))
                elif packet_type == PACKET_CONFIG:
                    self.print_config(sequence, payload)

    def print_telemetry(self, payload):
        if len(payload) != 44:
            print("Telemetry length error:", len(payload))
            return
        values = struct.unpack("<IBBbB" + "h" * 11 + "B" + "BBHHBBBhh", payload)
        row = {
            "tick_10ms": values[0], "running": values[1],
            "turn_state": values[2], "turn_dir": values[3],
            "logic_raw": "0x%02X" % values[4], "line_pos": values[5],
            "base_speed": values[6] / 100.0, "delta_speed": values[7] / 100.0,
            "left_target": values[8] / 100.0, "right_target": values[9] / 100.0,
            "encoder_left": values[10], "encoder_right": values[11],
            "pwm_left": values[12], "pwm_right": values[13],
            "uart_raw": "0x%02X" % values[17], "uart_valid": values[18],
            "rx_count": values[19], "request_count": values[20],
            "lost_ticks": values[21], "task": values[22], "task_state": values[23],
            "line_error": values[24], "filter_output": values[25] / 100.0,
        }
        print("T=%(tick_10ms)d R=%(running)d TASK=%(task)d/%(task_state)d TURN=%(turn_state)d/%(turn_dir)d "
              "UART=%(uart_raw)s OK=%(uart_valid)d LOGIC=%(logic_raw)s POS/ERR=%(line_pos)d/%(line_error)d "
              "LOST=%(lost_ticks)d DELTA/FILT=%(delta_speed).2f/%(filter_output).2f TARGET=%(left_target).2f/%(right_target).2f "
              "ENC=%(encoder_left)d/%(encoder_right)d PWM=%(pwm_left)d/%(pwm_right)d RX/REQ=%(rx_count)d/%(request_count)d" % row)
        if self.log_file:
            if self.writer is None:
                self.writer = csv.DictWriter(self.log_file, fieldnames=row.keys())
                self.writer.writeheader()
            self.writer.writerow(row)
            self.log_file.flush()

    @staticmethod
    def print_config(sequence, payload):
        if len(payload) != 37:
            print("Config length error:", len(payload))
            return
        data = struct.unpack("<Bhii hh hHHHHhhhhhh".replace(" ", ""), payload)
        print("CONFIG seq=%d ver=%d base=%.2f line=(%.6f, %.6f, %.2f) "
              "turn=(%.3f, %.3f) timing=(%d,%d,%d,%d) filter=(%.3f,%.3f) "
              "speed=(%.2f,%.2f,%.2f,%.2f)" %
              (sequence, data[0], data[1] / 100.0, data[2] / 1000000.0,
               data[3] / 1000000.0, data[4] / 100.0, data[5] / 1000.0,
               data[6] / 1000.0, data[7], data[8], data[9], data[10],
               data[11] / 1000.0, data[12] / 1000.0, data[13] / 100.0,
               data[14] / 100.0, data[15] / 100.0, data[16] / 100.0))


def q(value, scale):
    return int(round(float(value) * scale))


def handle_command(monitor, text):
    parts = text.split()
    if not parts:
        return True
    name = parts[0].lower()
    try:
        if name in ("quit", "exit"):
            return False
        if name in ("ping", "start", "stop", "get", "save", "load"):
            monitor.send(CMD[name])
        elif name == "base" and len(parts) == 2:
            monitor.send(CMD[name], struct.pack("<h", q(parts[1], 100)))
        elif name == "line" and len(parts) == 4:
            monitor.send(CMD[name], struct.pack("<iih", q(parts[1], 1000000),
                                                q(parts[2], 1000000), q(parts[3], 100)))
        elif name == "turn" and len(parts) == 3:
            monitor.send(CMD[name], struct.pack("<hh", q(parts[1], 1000), q(parts[2], 1000)))
        elif name == "timing" and len(parts) == 5:
            monitor.send(CMD[name], struct.pack("<HHHH", *map(int, parts[1:5])))
        elif name == "filter" and len(parts) == 3:
            monitor.send(CMD[name], struct.pack("<hh", q(parts[1], 1000), q(parts[2], 1000)))
        elif name == "speedpid" and len(parts) == 5:
            monitor.send(CMD[name], struct.pack("<hhhh", *[q(value, 100) for value in parts[1:5]]))
        else:
            print("Commands: ping, get, start, stop, base V, line KP KD LIMIT, "
                  "turn RATIO SCALE, timing MIN CONFIRM COOLDOWN LOST, "
                  "filter DELTA ENC, speedpid KP KI KD LIMIT, quit")
    except (ValueError, struct.error) as error:
        print("Invalid command:", error)
    return True


def main():
    parser = argparse.ArgumentParser(description="ModuleTesting HC-05 monitor")
    parser.add_argument("--port", required=True, help="Windows COM port, for example COM6")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--log", help="optional CSV log path")
    args = parser.parse_args()
    monitor = Monitor(args.port, args.baud, args.log)
    print("Connected. Type 'get' first, then 'start' or a parameter command.")
    try:
        while handle_command(monitor, input("> ")):
            pass
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        monitor.close()


if __name__ == "__main__":
    main()
