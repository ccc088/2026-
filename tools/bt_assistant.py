#!/usr/bin/env python3
"""Chinese desktop assistant for the line-following car HC-05 protocol."""
import argparse
import csv
import json
import os
import queue
import struct
import sys
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, scrolledtext, ttk

# PySerial is vendored with the assistant so the launcher does not require a
# system-wide Python installation.
VENDOR_DIR = Path(__file__).resolve().parent / "vendor"
if VENDOR_DIR.is_dir():
    sys.path.insert(0, str(VENDOR_DIR))

import serial

from bt_monitor import CMD, FrameParser, RESULT, frame, q

TELEMETRY_FORMAT = "<IBBbB" + "h" * 11 + "B" + "BBHHBBBhh"
CONFIG_FORMAT = "<BhiihhhHHHHhhhhhh"

ACK_TEXT = {
    "OK": "小车已接收",
    "BAD_LENGTH": "命令数据长度错误",
    "BAD_RANGE": "参数超出安全范围",
    "UNSAFE": "小车正在转弯，当前参数禁止修改",
    "UNSUPPORTED": "当前固件未启用此功能",
    "BUSY": "小车忙，请稍后重试",
}

TELEMETRY_LABELS = (
    ("running", "车辆运行"), ("selected_task", "当前题目"),
    ("task_state", "题目状态"), ("turn_state", "转弯状态"),
    ("turn_dir", "转弯方向"), ("uart_wire_raw", "模块原始位图"),
    ("uart_has_data", "UART1 已回包"), ("raw", "六路逻辑位图"),
    ("line_pos", "线位置"), ("line_error", "循迹误差"),
    ("line_lost_ticks", "连续丢线拍数"), ("filter_output", "滤波后差速"),
    ("delta_speed", "原始差速"), ("base_speed", "实际基础速度"),
    ("left_target", "左轮目标"), ("right_target", "右轮目标"),
    ("encoder_left", "左编码器"), ("encoder_right", "右编码器"),
    ("pwm_left", "左 PWM"), ("pwm_right", "右 PWM"),
    ("uart_rx_count", "UART1 回包计数"), ("uart_request_count", "UART1 请求计数"),
)


def decode_telemetry(payload):
    if len(payload) != struct.calcsize(TELEMETRY_FORMAT):
        raise ValueError("遥测数据长度为 %d" % len(payload))
    values = struct.unpack(TELEMETRY_FORMAT, payload)
    return {
        "tick_10ms": values[0], "running": values[1],
        "turn_state": values[2], "turn_dir": values[3],
        "raw": "0x%02X" % values[4], "line_pos": values[5],
        "base_speed": values[6] / 100.0, "delta_speed": values[7] / 100.0,
        "left_target": values[8] / 100.0, "right_target": values[9] / 100.0,
        "encoder_left": values[10], "encoder_right": values[11],
        "pwm_left": values[12], "pwm_right": values[13],
        "yaw": values[14] / 10.0, "gyro_z": values[15], "imu_valid": values[16],
        "uart_wire_raw": "0x%02X" % values[17], "uart_has_data": values[18],
        "uart_rx_count": values[19], "uart_request_count": values[20],
        "line_lost_ticks": values[21], "selected_task": values[22],
        "task_state": values[23], "line_error": values[24],
        "filter_output": values[25] / 100.0,
    }


def decode_config(payload):
    if len(payload) != struct.calcsize(CONFIG_FORMAT):
        raise ValueError("配置数据长度为 %d" % len(payload))
    data = struct.unpack(CONFIG_FORMAT, payload)
    return {
        "version": data[0], "base": data[1] / 100.0,
        "line_kp": data[2] / 1000000.0, "line_kd": data[3] / 1000000.0,
        "line_limit": data[4] / 100.0, "turn_ratio": data[5] / 1000.0,
        "turn_speed": data[6] / 1000.0, "min_ticks": data[7],
        "center_ticks": data[8], "cooldown_ticks": data[9], "lost_threshold": data[10],
        "filter": data[11] / 1000.0, "filter_output": data[12] / 1000.0,
        "speed_kp": data[13] / 100.0, "speed_ki": data[14] / 100.0,
        "speed_kd": data[15] / 100.0, "pwm_limit": data[16] / 100.0,
    }


class BluetoothAssistant:
    def __init__(self, root, port, baud, log_path, state_path):
        self.root = root
        self.port_name = port
        self.events = queue.Queue()
        self.parser = FrameParser()
        self.alive = True
        self.sequence = 0
        self.lock = threading.Lock()
        self.pending = {}
        self.last_telemetry_log = 0.0
        self.last_telemetry_at = time.monotonic()
        self.last_state_write_error_at = 0.0
        self.car_running = False
        self.state_path = Path(state_path)
        self.csv_file = open(log_path, "w", newline="", encoding="utf-8")
        self.csv_writer = None
        try:
            self.serial = serial.Serial(port, baudrate=baud, timeout=0.05)
        except serial.SerialException as error:
            self.csv_file.close()
            raise RuntimeError("无法打开 %s：%s" % (port, error)) from error

        self.status_var = tk.StringVar(value="已连接 %s，等待小车数据" % port)
        self.value_vars = {name: tk.StringVar(value="-") for name, _ in TELEMETRY_LABELS}
        self.param_vars = {
            "base": tk.StringVar(value="5"),
            "line_kp": tk.StringVar(value="0.0010"), "line_kd": tk.StringVar(value="0.0001"),
            "line_limit": tk.StringVar(value="1.2"), "turn_ratio": tk.StringVar(value="0.8"),
            "turn_speed": tk.StringVar(value="0.5"), "min_ticks": tk.StringVar(value="20"),
            "center_ticks": tk.StringVar(value="3"), "cooldown_ticks": tk.StringVar(value="12"),
            "lost_threshold": tk.StringVar(value="800"), "filter": tk.StringVar(value="0.3"),
            "filter_output": tk.StringVar(value="0.3"), "speed_kp": tk.StringVar(value="10"),
            "speed_ki": tk.StringVar(value="0.2"), "speed_kd": tk.StringVar(value="0"),
            "pwm_limit": tk.StringVar(value="300"),
        }
        self._build_ui(port, baud)
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()
        self.root.after(50, self._service_events)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def _build_ui(self, port, baud):
        self.root.title("循迹小车蓝牙调试助手")
        self.root.minsize(1020, 720)
        outer = ttk.Frame(self.root, padding=10)
        outer.grid(sticky="nsew")
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        outer.columnconfigure(0, weight=1)
        outer.rowconfigure(4, weight=1)

        ttk.Label(outer, text="循迹小车蓝牙调试助手", font=("Microsoft YaHei UI", 13, "bold")).grid(row=0, column=0, sticky="w")
        ttk.Label(outer, text="串口：%s  波特率：%d" % (port, baud)).grid(row=0, column=1, sticky="e")
        outer.columnconfigure(1, weight=1)
        ttk.Label(outer, textvariable=self.status_var, foreground="#184b82").grid(row=1, column=0, columnspan=2, sticky="ew", pady=(3, 7))

        actions = ttk.Frame(outer)
        actions.grid(row=2, column=0, columnspan=2, sticky="ew")
        ttk.Button(actions, text="读取当前参数", command=lambda: self.send_command(CMD["get"], b"", "读取当前参数")).grid(row=0, column=0, padx=(0, 6))
        ttk.Button(actions, text="启动小车", command=lambda: self.send_command(CMD["start"], b"", "启动小车")).grid(row=0, column=1, padx=6)
        ttk.Button(actions, text="停止小车", command=lambda: self.send_command(CMD["stop"], b"", "停止小车")).grid(row=0, column=2, padx=6)
        ttk.Button(actions, text="清空显示日志", command=self.clear_log).grid(row=0, column=3, padx=6)
        ttk.Label(actions, text="  参数设置后需等待“小车已接收”再继续。", foreground="#666666").grid(row=0, column=4, padx=8, sticky="w")

        content = ttk.PanedWindow(outer, orient="horizontal")
        content.grid(row=3, column=0, columnspan=2, rowspan=2, sticky="nsew", pady=(8, 0))
        outer.rowconfigure(3, weight=1)
        left = ttk.Frame(content, padding=(0, 0, 8, 0))
        right = ttk.Frame(content, padding=(8, 0, 0, 0))
        content.add(left, weight=1)
        content.add(right, weight=1)

        telemetry = ttk.LabelFrame(left, text="小车实时状态", padding=8)
        telemetry.pack(fill="x")
        for index, (name, label) in enumerate(TELEMETRY_LABELS):
            row, col = divmod(index, 2)
            ttk.Label(telemetry, text=label + "：").grid(row=row, column=col * 2, sticky="e", padx=(0, 3), pady=2)
            ttk.Label(telemetry, textvariable=self.value_vars[name], width=15).grid(row=row, column=col * 2 + 1, sticky="w", pady=2)

        parameters = ttk.LabelFrame(left, text="常用在线调参", padding=8)
        parameters.pack(fill="x", pady=(8, 0))
        self._parameter_row(parameters, 0, "基础速度", ["base"], "设置基础速度", self.set_base)
        self._parameter_row(parameters, 1, "循迹 Kp / Kd / 限幅", ["line_kp", "line_kd", "line_limit"], "设置循迹", self.set_line)
        self._parameter_row(parameters, 2, "转弯力度 / 转弯速度", ["turn_ratio", "turn_speed"], "设置转弯", self.set_turn)
        ttk.Label(parameters, text="转弯状态为 1 或 2 时，部分参数会被小车拒绝，属于保护机制。", foreground="#666666").grid(row=3, column=0, columnspan=5, sticky="w", pady=(5, 0))

        advanced = ttk.LabelFrame(left, text="高级参数（停车后设置）", padding=8)
        advanced.pack(fill="x", pady=(8, 0))
        self._parameter_row(advanced, 0, "转弯时序", ["min_ticks", "center_ticks", "cooldown_ticks", "lost_threshold"], "设置时序", self.set_timing)
        self._parameter_row(advanced, 1, "滤波输入 / 输出", ["filter", "filter_output"], "设置滤波", self.set_filter)
        self._parameter_row(advanced, 2, "速度 PID / PWM 限幅", ["speed_kp", "speed_ki", "speed_kd", "pwm_limit"], "设置内环", self.set_speed_pid)

        log_box = ttk.LabelFrame(right, text="通信记录", padding=8)
        log_box.pack(fill="both", expand=True)
        self.log = scrolledtext.ScrolledText(log_box, height=24, state="disabled", wrap="word", font=("Consolas", 10))
        self.log.pack(fill="both", expand=True)
        self._append_log("已打开 %s。小车上电并按 Key2 启动后，这里会显示实时状态。" % port)

    def _parameter_row(self, parent, row, label, keys, button_text, callback):
        ttk.Label(parent, text=label + "：").grid(row=row, column=0, sticky="e", padx=(0, 4), pady=3)
        for index, key in enumerate(keys):
            ttk.Entry(parent, textvariable=self.param_vars[key], width=9).grid(row=row, column=index + 1, sticky="w", padx=2, pady=3)
        ttk.Button(parent, text=button_text, command=callback).grid(row=row, column=5, sticky="e", padx=(7, 0), pady=3)

    def _read_loop(self):
        try:
            while self.alive:
                data = self.serial.read(64)
                if data:
                    for packet_type, sequence, payload in self.parser.feed(data):
                        self.events.put((packet_type, sequence, payload))
        except (serial.SerialException, OSError) as error:
            self.events.put(("error", 0, str(error)))

    def _values(self, *keys):
        return [self.param_vars[key].get().strip() for key in keys]

    def set_base(self):
        try:
            self.send_command(CMD["base"], struct.pack("<h", q(self._values("base")[0], 100)), "设置基础速度")
        except (ValueError, struct.error) as error:
            self.show_value_error(error)

    def set_line(self):
        try:
            kp, kd, limit = self._values("line_kp", "line_kd", "line_limit")
            self.send_command(CMD["line"], struct.pack("<iih", q(kp, 1000000), q(kd, 1000000), q(limit, 100)), "设置循迹参数")
        except (ValueError, struct.error) as error:
            self.show_value_error(error)

    def set_turn(self):
        try:
            ratio, speed = self._values("turn_ratio", "turn_speed")
            self.send_command(CMD["turn"], struct.pack("<hh", q(ratio, 1000), q(speed, 1000)), "设置转弯参数")
        except (ValueError, struct.error) as error:
            self.show_value_error(error)

    def set_timing(self):
        try:
            values = [int(value) for value in self._values("min_ticks", "center_ticks", "cooldown_ticks", "lost_threshold")]
            self.send_command(CMD["timing"], struct.pack("<HHHH", *values), "设置转弯时序")
        except (ValueError, struct.error) as error:
            self.show_value_error(error)

    def set_filter(self):
        try:
            input_filter, output_filter = self._values("filter", "filter_output")
            self.send_command(CMD["filter"], struct.pack("<hh", q(input_filter, 1000), q(output_filter, 1000)), "设置滤波")
        except (ValueError, struct.error) as error:
            self.show_value_error(error)

    def set_speed_pid(self):
        try:
            values = [q(value, 100) for value in self._values("speed_kp", "speed_ki", "speed_kd", "pwm_limit")]
            self.send_command(CMD["speedpid"], struct.pack("<hhhh", *values), "设置速度内环")
        except (ValueError, struct.error) as error:
            self.show_value_error(error)

    def show_value_error(self, error):
        self.status_var.set("参数格式错误，请只填写数字")
        messagebox.showerror("参数格式错误", "请检查输入内容：%s" % error)

    def send_command(self, command, payload, description):
        packet = frame(0x10, 0, bytes((command,)) + payload)
        with self.lock:
            self.sequence = (self.sequence + 1) & 0xFF
            sequence = self.sequence
            packet = frame(0x10, sequence, bytes((command,)) + payload)
            try:
                written = self.serial.write(packet)
                self.serial.flush()
            except (serial.SerialException, OSError) as error:
                message = "%s send failed: %s" % (description, error)
                self.status_var.set(message)
                self._append_log(message)
                return

        if written != len(packet):
            message = "%s incomplete write: %d/%d bytes" % (description, written, len(packet))
            self.status_var.set(message)
            self._append_log(message)
            return

        self.pending[sequence] = (time.monotonic(), description, command)
        self.status_var.set("已发送“%s”，等待小车应答..." % description)
        self._append_log("发送：%s（%d 字节，等待应答）" % (description, len(packet)))

    def _service_events(self):
        try:
            while True:
                try:
                    packet_type, sequence, payload = self.events.get_nowait()
                except queue.Empty:
                    break
                try:
                    if packet_type == 0x01:
                        self._handle_telemetry(payload)
                    elif packet_type == 0x11 and len(payload) == 3:
                        self._handle_ack(sequence, payload)
                    elif packet_type == 0x12:
                        self._handle_config(payload)
                    elif packet_type == "error":
                        self.status_var.set("串口已断开：%s" % payload)
                        self._append_log("串口错误：%s" % payload)
                except Exception as error:
                    self.status_var.set("接收一帧数据时发生错误，但接收仍会继续。")
                    self._append_log("接收处理错误：%s" % error)
            self._check_timeouts()
        except Exception as error:
            self.status_var.set("接收界面发生错误，正在继续监听。")
            self._append_log("接收循环错误：%s" % error)
        finally:
            if self.alive:
                self.root.after(50, self._service_events)

    def _handle_ack(self, sequence, payload):
        pending = self.pending.pop(sequence, None)
        result = RESULT.get(payload[2], "UNKNOWN")
        explanation = ACK_TEXT.get(result, "小车返回未知结果")
        description = pending[1] if pending else "命令"
        if result == "OK" and payload[1] == CMD["start"]:
            self.car_running = True
        elif result == "OK" and payload[1] == CMD["stop"]:
            self.car_running = False
        self.status_var.set("%s：%s" % (description, explanation))
        self._append_log("应答：%s -> %s" % (description, explanation))

    def _handle_config(self, payload):
        try:
            config = decode_config(payload)
        except ValueError as error:
            self._append_log("配置读取失败：%s" % error)
            return
        for key, value in config.items():
            if key in self.param_vars:
                self.param_vars[key].set(str(value))
        self._append_log("已读取当前参数，已填入左侧设置框。")

    def _handle_telemetry(self, payload):
        try:
            state = decode_telemetry(payload)
        except ValueError as error:
            self._append_log("遥测解析失败：%s" % error)
            return
        for name, value in state.items():
            if name in self.value_vars:
                self.value_vars[name].set(str(value))
        self.car_running = bool(state["running"])
        if not self.pending:
            self.status_var.set("正在接收整车状态：运行=%s，循迹回包=%s" %
                                ("是" if state["running"] else "否",
                                 "正常" if state["uart_has_data"] else "未收到"))
        if self.csv_writer is None:
            self.csv_writer = csv.DictWriter(self.csv_file, fieldnames=state.keys())
            self.csv_writer.writeheader()
        self.csv_writer.writerow(state)
        self.csv_file.flush()
        self._write_latest_state(state)
        self.last_telemetry_at = time.monotonic()
        if time.monotonic() - self.last_telemetry_log >= 1.0:
            self.last_telemetry_log = time.monotonic()
            self._append_log("整车：运行=%d，题目=%d/%d，转弯=%d/%d，原始=%s，逻辑=%s，位置/误差=%d/%d，丢线=%d，差速=%.2f/%.2f，目标=%.2f/%.2f，编码器=%d/%d，PWM=%d/%d，UART=%d/%d" %
                             (state["running"], state["selected_task"], state["task_state"],
                              state["turn_state"], state["turn_dir"], state["uart_wire_raw"], state["raw"],
                              state["line_pos"], state["line_error"], state["line_lost_ticks"],
                              state["delta_speed"], state["filter_output"], state["left_target"], state["right_target"],
                              state["encoder_left"], state["encoder_right"], state["pwm_left"], state["pwm_right"],
                              state["uart_rx_count"], state["uart_request_count"]))

    def _check_timeouts(self):
        now = time.monotonic()
        expired = [sequence for sequence, item in self.pending.items() if now - item[0] > 1.2]
        for sequence in expired:
            _, description, _ = self.pending.pop(sequence)
            message = "%s未收到应答，请检查 COM 口、蓝牙连接和车端固件。" % description
            self.status_var.set(message)
            self._append_log("超时：" + message)
        if self.car_running and not self.pending and time.monotonic() - self.last_telemetry_at > 2.0:
            self.status_var.set("超过 2 秒未收到车端数据：请检查小车供电和 HC-05 连接。")

    def _write_latest_state(self, state):
        temporary = self.state_path.with_suffix(".tmp")
        try:
            temporary.write_text(json.dumps(state, ensure_ascii=False, indent=2), encoding="utf-8")
            os.replace(temporary, self.state_path)
        except OSError as error:
            # A reader such as an editor or antivirus can briefly lock this
            # optional state file. It must never stop serial processing.
            now = time.monotonic()
            if now - self.last_state_write_error_at > 5.0:
                self.last_state_write_error_at = now
                self._append_log("实时状态文件暂时无法写入：%s" % error)

    def clear_log(self):
        self.log.configure(state="normal")
        self.log.delete("1.0", "end")
        self.log.configure(state="disabled")
        self._append_log("已清空当前窗口显示。CSV 和实时状态文件未删除。")

    def _append_log(self, text):
        self.log.configure(state="normal")
        self.log.insert("end", time.strftime("%H:%M:%S ") + text + "\n")
        self.log.see("end")
        self.log.configure(state="disabled")

    def close(self):
        self.alive = False
        self.reader.join(timeout=0.5)
        self.serial.close()
        self.csv_file.close()
        self.root.destroy()


def main():
    parser = argparse.ArgumentParser(description="循迹小车蓝牙调试助手")
    parser.add_argument("--port", default="COM14", help="蓝牙串口，例如 COM14")
    parser.add_argument("--baud", type=int, default=9600)
    parser.add_argument("--log", default="bt_session.csv")
    parser.add_argument("--state-file", default="tools/bt_live_state.json")
    args = parser.parse_args()
    root = tk.Tk()
    try:
        BluetoothAssistant(root, args.port, args.baud, args.log, args.state_file)
    except RuntimeError as error:
        root.withdraw()
        messagebox.showerror("无法连接蓝牙串口", str(error))
        root.destroy()
        return
    root.mainloop()


if __name__ == "__main__":
    main()
