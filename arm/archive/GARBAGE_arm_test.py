#!/usr/bin/env python3
"""
GARBAGE_arm_test.py: one window for arm desk tests A and B.

Instead of juggling terminals, this app:
  - starts/stops arm_control_node, arm_firmware_node and gamepad_input_pub
    (their output lands in the Logs tab),
  - publishes the fake arm_position_feedback for test A,
  - sends arm_position_cmd / calibration / fault acks for test B,
  - shows arm_position_cmd, the arm gamepad, feedback and MQTT traffic live,
  - keeps a checklist for each test.

Run it on the Ubuntu laptop, from the rover-2025 workspace root:
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 arm/archive/GARBAGE_arm_test.py

Needs python3-tk (sudo apt install python3-tk). The MQTT panel needs
paho-mqtt, and test B needs Mosquitto running.
"""

import collections
import math
import os
import queue
import re
import signal
import subprocess
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import Bool, Float32MultiArray
    from std_srvs.srv import Trigger
    from msg_srv_interface.msg import GamePadInput
except ImportError as error:
    raise SystemExit(
        f"Can't import the ROS packages ({error}).\n"
        "Source /opt/ros/humble/setup.bash and install/setup.bash first."
    )

try:
    import paho.mqtt.client as mqtt
except ImportError:
    mqtt = None

try:
    from rover_embedded.arm.esc_can.archive_can_mqtt import topic_arb_id
    from rover_embedded.arm.esc_can.protocol import decode_can_id
except ImportError:
    topic_arb_id = None
    decode_can_id = None


# ---------------------------------------------------------------- constants

JOINTS = ["waist", "shoulder", "elbow", "pitch", "roll", "end_effector"]
MOTOR_NAMES = {8: "waist", 9: "shoulder", 10: "elbow", 11: "pitch", 12: "roll", 13: "end_effector"}

PROCESSES = {
    "arm_control_node": ["ros2", "run", "arm", "arm_control_node"],
    "arm_firmware_node": ["ros2", "run", "arm", "arm_firmware_node"],
    "gamepad_input_pub": ["ros2", "run", "human_control_interface", "gamepad_input_pub"],
}

# Strips the escape codes that os.system("clear") writes into the pipe.
ANSI = re.compile(r"\x1b\[[0-9;?]*[A-Za-z]|\x1b[()][0-9A-Za-z]|\x1bc")

# Colours of the Fleurdelisé: Quebec blue and white, on a deep navy.
QC_BLUE = "#003DA5"
BG = "#061A3D"
CARD = "#0B2856"
CARD_EDGE = "#1A3F80"
TEXT = "#F5F8FD"
MUTED = "#9FB4D8"
ACCENT = "#FFFFFF"   # titles, main buttons, selected tab (the white cross)
WARN = "#F2B84B"     # warnings and problems only
FLASH = "#7FB8FF"    # a value in arm_position_cmd that just changed
GREEN = "#5CD08A"
RED = "#E5604D"
DARK = "#041330"

FONT = ("DejaVu Sans", 11)
FONT_BOLD = ("DejaVu Sans", 11, "bold")
FONT_SMALL = ("DejaVu Sans", 10)
FONT_TITLE = ("DejaVu Sans", 18, "bold")
FONT_CARD = ("DejaVu Sans", 12, "bold")
MONO = ("DejaVu Sans Mono", 10)
MONO_BIG = ("DejaVu Sans Mono", 12)

CHECKS_A = [
    ("Joint moves", "Joint mode: right stick up/down moves ONE slot in arm_position_cmd."),
    ("Switch joint", "Triangle / X moves 'Current joint' by one. Wraps after 6."),
    ("Speed", "Square / O makes the same stick push give a bigger / smaller step."),
    ("Held button", "Hold Triangle: the joint switches once, not every 0.1 s."),
    ("Home", "One fault ack 'True' + 'calibration service is not ready yet' warning."),
    ("IK", "Start -> IK mode, then D-pad up/down changes several slots at once."),
]
CHECKS_B = [
    ("Feedback", "6 x nan at about 10 msg/s. Diagnostics: 48 nan."),
    ("One command", "Check-2 preset -> 3 TX frames (waist, shoulder, elbow), none for NaN."),
    ("Calibrate", "Reply success + 'Calibration command sent', and 6 TX frames."),
    ("Fault ack", "6 TX frames."),
    ("Short command", "Check-5 preset (2 values) -> 2 frames today (no length check)."),
    ("Broker drop", "Stop + start Mosquitto: node survives, logs 'Connected to MQTT broker' again."),
]


def fmt(value):
    return "   nan" if math.isnan(value) else f"{value:+.3f}"


def parse_floats(texts):
    """'nan', '0.5', '-1' -> floats. Raises ValueError on anything else."""
    return [float(t.strip()) for t in texts]


# ---------------------------------------------------------------- ROS side

class TestNode(Node):
    """All ROS traffic for the app. Callbacks run on the executor thread,
    so they only put events on the queue; the Tk thread reads them."""

    def __init__(self, events):
        super().__init__("garbage_arm_test")
        self.events = events
        self.fake_enabled = False
        self.fake_values = [0.0] * 6

        self.feedback_pub = self.create_publisher(Float32MultiArray, "arm_position_feedback", 10)
        self.cmd_pub = self.create_publisher(Float32MultiArray, "arm_position_cmd", 10)
        self.gamepad_pub = self.create_publisher(GamePadInput, "gamepad_input_arm", 10)
        self.ack_pub = self.create_publisher(Bool, "acknowledge_arm_faults", 10)
        self.calibration_client = self.create_client(Trigger, "calibration_service")

        self.create_subscription(Float32MultiArray, "arm_position_cmd",
                                 lambda m: events.put(("cmd", list(m.data))), 10)
        self.create_subscription(Float32MultiArray, "arm_position_feedback",
                                 lambda m: events.put(("feedback", list(m.data))), 10)
        self.create_subscription(Float32MultiArray, "arm_diagnostics",
                                 lambda m: events.put(("diag", list(m.data))), 10)
        self.create_subscription(Bool, "acknowledge_arm_faults",
                                 lambda m: events.put(("ack", m.data)), 10)
        self.create_subscription(GamePadInput, "gamepad_input_arm",
                                 lambda m: events.put(("pad", m)), 10)

        self.create_timer(0.1, self.publish_fake_feedback)

    def publish_fake_feedback(self):
        if self.fake_enabled:
            self.feedback_pub.publish(Float32MultiArray(data=list(self.fake_values)))

    def send_cmd(self, values):
        self.cmd_pub.publish(Float32MultiArray(data=[float(v) for v in values]))

    def send_gamepad(self, **buttons):
        msg = GamePadInput()
        for name, value in buttons.items():
            setattr(msg, name, value)
        self.gamepad_pub.publish(msg)

    def send_ack(self):
        self.ack_pub.publish(Bool(data=True))

    def calibrate(self):
        if not self.calibration_client.service_is_ready():
            self.events.put(("calib", "Service not ready: is arm_firmware_node running?"))
            return
        future = self.calibration_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_calibration)

    def _on_calibration(self, future):
        result = future.result()
        if result is None:
            self.events.put(("calib", "No response"))
        else:
            self.events.put(("calib", f"success={result.success}: {result.message}"))


# ---------------------------------------------------------------- MQTT side

class MqttMonitor:
    """Watches arm/can/# on the local broker (what mosquitto_sub would show)."""

    def __init__(self, events):
        self.events = events
        self.client = None

    def start(self, host="localhost", port=1883):
        if mqtt is None:
            self.events.put(("mqtt_state", "paho-mqtt missing"))
            return
        client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        client.on_connect = self._on_connect
        client.on_disconnect = self._on_disconnect
        client.on_message = self._on_message
        client.reconnect_delay_set(1, 5)
        client.connect_async(host, port)
        client.loop_start()
        self.client = client

    def stop(self):
        if self.client is not None:
            self.client.disconnect()
            self.client.loop_stop()

    def _on_connect(self, client, userdata, flags, reason_code, properties):
        if reason_code.is_failure:
            self.events.put(("mqtt_state", f"refused ({reason_code})"))
            return
        client.subscribe("arm/can/#")
        self.events.put(("mqtt_state", "connected"))

    def _on_disconnect(self, client, userdata, flags, reason_code, properties):
        self.events.put(("mqtt_state", "disconnected"))

    def _on_message(self, client, userdata, message):
        payload = message.payload.decode(errors="replace")
        self.events.put(("mqtt", message.topic, payload))


# ---------------------------------------------------------------- child processes

class ManagedProcess:
    """One `ros2 run ...` child. Its output goes to the event queue line by line."""

    def __init__(self, name, cmd, events):
        self.name = name
        self.cmd = cmd
        self.events = events
        self.proc = None

    @property
    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        if self.running:
            return
        env = dict(os.environ, PYTHONUNBUFFERED="1", RCUTILS_COLORIZED_OUTPUT="0")
        try:
            self.proc = subprocess.Popen(
                self.cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                stdin=subprocess.DEVNULL, text=True, bufsize=1, env=env,
                start_new_session=True,  # own process group, so Stop reaches ros2 run's child too
            )
        except FileNotFoundError as error:
            self.events.put(("log", self.name, f"[app] could not start: {error}"))
            return
        self.events.put(("log", self.name, f"[app] started: {' '.join(self.cmd)}"))
        threading.Thread(target=self._read_output, daemon=True).start()

    def _read_output(self):
        proc = self.proc
        for line in proc.stdout:
            self.events.put(("log", self.name, line.rstrip("\n")))
        self.events.put(("exit", self.name, proc.wait()))

    def stop(self):
        if not self.running:
            return
        try:
            os.killpg(self.proc.pid, signal.SIGINT)  # same as Ctrl+C
        except ProcessLookupError:
            return
        threading.Thread(target=self._kill_if_stuck, args=(self.proc,), daemon=True).start()

    @staticmethod
    def _kill_if_stuck(proc):
        try:
            proc.wait(timeout=4)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass


# ---------------------------------------------------------------- small UI helpers

def card(parent, title):
    """A dark rounded-looking panel with a title. Returns the body frame."""
    outer = tk.Frame(parent, bg=CARD, highlightbackground=CARD_EDGE, highlightthickness=1)
    tk.Label(outer, text=title, bg=CARD, fg=ACCENT, font=FONT_CARD, anchor="w").pack(
        fill="x", padx=14, pady=(10, 4))
    body = tk.Frame(outer, bg=CARD)
    body.pack(fill="both", expand=True, padx=14, pady=(0, 12))
    return outer, body


def button(parent, text, command, accent=False, width=None):
    return tk.Button(
        parent, text=text, command=command, width=width,
        bg=ACCENT if accent else CARD_EDGE, fg=QC_BLUE if accent else TEXT,
        activebackground="#DCE6F7" if accent else "#24508F",
        activeforeground=QC_BLUE if accent else TEXT,
        relief="flat", bd=0, padx=12, pady=5, font=FONT_BOLD if accent else FONT,
        cursor="hand2", disabledforeground="#5873A3",
    )


def label(parent, text="", fg=TEXT, font=FONT, **kw):
    return tk.Label(parent, text=text, bg=CARD, fg=fg, font=font, anchor="w", justify="left", **kw)


def draw_fleur_de_lis(canvas, cx, cy, size, color):
    """One fleur-de-lis pointing up, centred on (cx, cy), `size` px tall."""
    s = size / 2

    def pts(points):
        return [c for x, y in points for c in (cx + x * s, cy + y * s)]

    # middle petal
    canvas.create_polygon(pts([(0, -1), (0.3, -0.55), (0.24, -0.15), (0, 0.08),
                               (-0.24, -0.15), (-0.3, -0.55)]),
                          fill=color, outline="", smooth=True)
    # side petals, curling out and down
    for side in (1, -1):
        canvas.create_polygon(pts([(0.1 * side, 0.05), (0.3 * side, -0.45), (0.7 * side, -0.62),
                                   (0.95 * side, -0.38), (0.82 * side, -0.08), (0.62 * side, -0.3),
                                   (0.5 * side, -0.02), (0.3 * side, 0.12)]),
                              fill=color, outline="", smooth=True)
    # the band across the middle
    canvas.create_rectangle(cx - 0.48 * s, cy + 0.08 * s, cx + 0.48 * s, cy + 0.26 * s,
                            fill=color, outline="")
    # the foot under the band
    canvas.create_polygon(pts([(-0.14, 0.26), (0.14, 0.26), (0.36, 0.72), (0, 0.5), (-0.36, 0.72)]),
                          fill=color, outline="")


def draw_quebec_flag(canvas, width, height):
    """The Fleurdelisé: blue field, white cross, a white fleur-de-lis in each quarter."""
    canvas.create_rectangle(0, 0, width, height, fill=QC_BLUE, outline="")
    bar = height * 0.17
    canvas.create_rectangle(width / 2 - bar / 2, 0, width / 2 + bar / 2, height, fill=ACCENT, outline="")
    canvas.create_rectangle(0, height / 2 - bar / 2, width, height / 2 + bar / 2, fill=ACCENT, outline="")
    quarter_w = (width - bar) / 2
    quarter_h = (height - bar) / 2
    for qx in (quarter_w / 2, width - quarter_w / 2):
        for qy in (quarter_h / 2, height - quarter_h / 2):
            draw_fleur_de_lis(canvas, qx, qy, quarter_h * 0.8, ACCENT)


class Checklist:
    def __init__(self, parent, title, checks):
        self.title = title
        self.frame, body = card(parent, title)
        self.vars = []
        for i, (name, expect) in enumerate(checks, start=1):
            var = tk.BooleanVar(value=False)
            row = tk.Frame(body, bg=CARD)
            row.pack(fill="x", pady=4)
            tk.Checkbutton(row, variable=var, bg=CARD, activebackground=CARD,
                           selectcolor=DARK, fg=TEXT, highlightthickness=0).pack(side="left", anchor="n")
            text = tk.Frame(row, bg=CARD)
            text.pack(side="left", fill="x", expand=True)
            label(text, f"{i}. {name}", font=FONT_BOLD).pack(anchor="w")
            label(text, expect, fg=MUTED, font=FONT_SMALL, wraplength=300).pack(anchor="w")
            self.vars.append((name, var))
        button(body, "Copy results", self.copy).pack(anchor="w", pady=(10, 0))

    def copy(self):
        lines = [self.title]
        for i, (name, var) in enumerate(self.vars, start=1):
            lines.append(f"  [{'x' if var.get() else ' '}] {i}. {name}")
        self.frame.clipboard_clear()
        self.frame.clipboard_append("\n".join(lines))


# ---------------------------------------------------------------- the app

class App:
    def __init__(self, root):
        self.root = root
        self.events = queue.Queue()

        rclpy.init()
        self.node = TestNode(self.events)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

        self.mqtt = MqttMonitor(self.events)
        self.mqtt.start()

        self.procs = {name: ManagedProcess(name, cmd, self.events) for name, cmd in PROCESSES.items()}
        self.logs = {name: collections.deque(maxlen=3000) for name in PROCESSES}
        self.recent_control_lines = collections.deque(maxlen=24)

        self.counts = collections.Counter()  # messages per stream this second
        self.rates = {}
        self.prev_cmd = None
        self.ack_true = 0
        self.tx_since_action = 0
        self.rx_total = 0
        self.tx_total = 0
        self.mqtt_reconnects = 0
        self.mosquitto_state = "?"
        self.mqtt_state = "connecting"

        self._build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self.close)
        self.root.after(50, self.poll_events)
        self.root.after(1000, self.every_second)

    # ------------------------------------------------------------ layout

    def _build_ui(self):
        self.root.title("Arm desk test")
        self.root.configure(bg=BG)
        self.root.geometry("1560x940")

        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TNotebook", background=BG, borderwidth=0)
        style.configure("TNotebook.Tab", background=CARD, foreground=TEXT, padding=(18, 7), font=FONT_BOLD)
        style.map("TNotebook.Tab", background=[("selected", ACCENT)], foreground=[("selected", QC_BLUE)])
        style.configure("Treeview", background=CARD, fieldbackground=CARD, foreground=TEXT,
                        rowheight=22, font=MONO, borderwidth=0)
        style.configure("Treeview.Heading", background=CARD_EDGE, foreground=TEXT, font=FONT_BOLD)
        style.configure("TCombobox", fieldbackground=CARD_EDGE, background=CARD_EDGE, foreground=TEXT)

        # header: title + status chips + warning banner
        header = tk.Frame(self.root, bg=BG)
        header.pack(fill="x", padx=18, pady=(14, 6))
        flag = tk.Canvas(header, width=84, height=56, bg=BG, highlightthickness=1,
                         highlightbackground=CARD_EDGE)
        draw_quebec_flag(flag, 84, 56)
        flag.pack(side="left", padx=(0, 14))
        tk.Label(header, text="Arm desk test", bg=BG, fg=TEXT, font=FONT_TITLE).pack(side="left")
        tk.Label(header, text="  A: gamepad -> angles     B: angles -> MQTT", bg=BG, fg=MUTED,
                 font=FONT).pack(side="left")
        self.chip_mosquitto = tk.Label(header, bg=BG, font=FONT_BOLD)
        self.chip_mosquitto.pack(side="right", padx=(12, 0))
        self.chip_mqtt = tk.Label(header, bg=BG, font=FONT_BOLD)
        self.chip_mqtt.pack(side="right", padx=(12, 0))

        self.banner = tk.Label(self.root, bg=WARN, fg=DARK, font=FONT_BOLD, anchor="w", padx=14, pady=6)

        main = tk.Frame(self.root, bg=BG)
        main.pack(fill="both", expand=True, padx=18, pady=(4, 16))
        self.main = main

        self._build_process_panel(main)

        notebook = ttk.Notebook(main)
        notebook.pack(side="left", fill="both", expand=True, padx=(14, 0))
        tab_a = tk.Frame(notebook, bg=BG)
        tab_b = tk.Frame(notebook, bg=BG)
        tab_logs = tk.Frame(notebook, bg=BG)
        notebook.add(tab_a, text="Test A: arm_control_node")
        notebook.add(tab_b, text="Test B: arm_firmware_node")
        notebook.add(tab_logs, text="Logs")
        self._build_test_a(tab_a)
        self._build_test_b(tab_b)
        self._build_logs(tab_logs)

    def _build_process_panel(self, parent):
        frame, body = card(parent, "Processes")
        frame.pack(side="left", fill="y")
        self.proc_widgets = {}
        for name in PROCESSES:
            row = tk.Frame(body, bg=CARD)
            row.pack(fill="x", pady=8)
            top = tk.Frame(row, bg=CARD)
            top.pack(fill="x")
            dot = label(top, "●", fg=MUTED, font=FONT_CARD)
            dot.pack(side="left")
            label(top, name, font=FONT_BOLD).pack(side="left", padx=(6, 0))
            toggle = button(row, "Start", lambda n=name: self.toggle_process(n), width=10)
            toggle.pack(anchor="w", pady=(6, 2))
            last = label(row, "not running", fg=MUTED, font=FONT_SMALL, wraplength=240)
            last.pack(anchor="w")
            self.proc_widgets[name] = (dot, toggle, last)
        label(body, "Stop = Ctrl+C. Closing the window\nstops everything it started.",
              fg=MUTED, font=FONT_SMALL).pack(anchor="w", pady=(16, 0))

    def _columns(self, tab):
        cols = []
        for weight in (3, 3, 2):
            col = tk.Frame(tab, bg=BG)
            col.pack(side="left", fill="both", expand=bool(weight), padx=(0, 12), pady=12)
            cols.append(col)
        return cols

    def _joint_entries(self, parent, defaults):
        grid = tk.Frame(parent, bg=CARD)
        grid.pack(fill="x", pady=(6, 6))
        entries = []
        for i, joint in enumerate(JOINTS):
            label(grid, joint, fg=MUTED, font=FONT_SMALL).grid(row=0, column=i, sticky="w", padx=2)
            entry = tk.Entry(grid, width=8, bg=DARK, fg=TEXT, insertbackground=TEXT,
                             relief="flat", font=MONO_BIG, justify="center")
            entry.insert(0, defaults[i])
            entry.grid(row=1, column=i, padx=2, pady=2)
            entries.append(entry)
        return entries

    @staticmethod
    def _set_entries(entries, values):
        for entry, value in zip(entries, values):
            entry.delete(0, "end")
            entry.insert(0, value)

    def _value_table(self, parent):
        """6 rows: joint | rad | deg. Returns the label pairs."""
        grid = tk.Frame(parent, bg=CARD)
        grid.pack(fill="x", pady=(4, 4))
        for c, head in enumerate(("joint", "rad", "deg")):
            label(grid, head, fg=MUTED, font=FONT_SMALL).grid(row=0, column=c, sticky="w", padx=(0, 24))
        cells = []
        for r, joint in enumerate(JOINTS, start=1):
            label(grid, joint, font=FONT).grid(row=r, column=0, sticky="w", padx=(0, 24))
            rad = label(grid, "  -", font=MONO_BIG)
            rad.grid(row=r, column=1, sticky="w", padx=(0, 24))
            deg = label(grid, "  -", fg=MUTED, font=MONO_BIG)
            deg.grid(row=r, column=2, sticky="w")
            cells.append((rad, deg))
        return cells

    def _build_test_a(self, tab):
        left, mid, right = self._columns(tab)

        frame, body = card(left, "1. Set up")
        frame.pack(fill="x", pady=(0, 12))
        label(body, "Stops arm_firmware_node, starts arm_control_node + gamepad_input_pub,\n"
                    "turns fake feedback on. Plug in BOTH controllers: the 2nd one is the arm.",
              fg=MUTED, font=FONT_SMALL).pack(anchor="w", pady=(0, 8))
        button(body, "Set up test A", self.setup_test_a, accent=True).pack(anchor="w")

        frame, body = card(left, "2. Fake feedback  (arm_position_feedback, 10 Hz)")
        frame.pack(fill="x", pady=(0, 12))
        self.fake_var = tk.BooleanVar(value=False)
        tk.Checkbutton(body, text="Publish fake feedback", variable=self.fake_var,
                       command=self.apply_fake, bg=CARD, fg=TEXT, selectcolor=DARK,
                       activebackground=CARD, activeforeground=TEXT, font=FONT_BOLD,
                       highlightthickness=0).pack(anchor="w")
        self.fake_entries = self._joint_entries(body, ["0.0"] * 6)
        row = tk.Frame(body, bg=CARD)
        row.pack(fill="x")
        button(row, "Apply", self.apply_fake).pack(side="left")
        button(row, "All zero", lambda: (self._set_entries(self.fake_entries, ["0.0"] * 6),
                                         self.apply_fake())).pack(side="left", padx=6)
        button(row, "Bent pose (guess)",
               lambda: (self._set_entries(self.fake_entries, ["0.0", "0.5", "-1.0", "0.5", "0.0", "0.0"]),
                        self.apply_fake())).pack(side="left")
        label(body, "Radians. Commands won't build up over presses: this keeps resetting them.",
              fg=MUTED, font=FONT_SMALL).pack(anchor="w", pady=(8, 0))

        frame, body = card(left, "No controller? Fake a press")
        frame.pack(fill="x")
        row = tk.Frame(body, bg=CARD)
        row.pack(fill="x")
        self.inject_buttons = [
            button(row, "Hold Triangle 2 s", lambda: self.inject_hold("triangle_button", 2.0)),
            button(row, "Press Home", lambda: self.inject_press("home_button")),
            button(row, "Press Start", lambda: self.inject_press("start_button")),
        ]
        for b in self.inject_buttons:
            b.pack(side="left", padx=(0, 6))
        self.inject_note = label(body, "", fg=MUTED, font=FONT_SMALL)
        self.inject_note.pack(anchor="w", pady=(6, 0))

        frame, body = card(mid, "arm_position_cmd  (what the arm would be told)")
        frame.pack(fill="x", pady=(0, 12))
        self.cmd_rate = label(body, "no messages yet", fg=MUTED, font=FONT_SMALL)
        self.cmd_rate.pack(anchor="w")
        self.cmd_cells = self._value_table(body)
        self.cmd_hint = label(body, "", fg=WARN, font=FONT_SMALL, wraplength=480)
        self.cmd_hint.pack(anchor="w")

        frame, body = card(mid, "arm_control_node")
        frame.pack(fill="x", pady=(0, 12))
        self.mode_label = label(body, "Mode: ?", font=FONT_BOLD)
        self.mode_label.pack(anchor="w")
        self.joint_label = label(body, "Current joint: ?", font=FONT_BOLD)
        self.joint_label.pack(anchor="w")
        self.ack_label = label(body, "Fault acks (True): 0")
        self.ack_label.pack(anchor="w")
        self.warn_label = label(body, "Last warning: none", fg=MUTED, font=FONT_SMALL, wraplength=480)
        self.warn_label.pack(anchor="w", pady=(4, 0))

        frame, body = card(mid, "Arm gamepad  (gamepad_input_arm)")
        frame.pack(fill="x")
        self.pad_rate = label(body, "no messages: is the 2nd controller plugged in?", fg=MUTED, font=FONT_SMALL)
        self.pad_rate.pack(anchor="w")
        self.pad_buttons = label(body, "Buttons: -", font=MONO)
        self.pad_buttons.pack(anchor="w", pady=(4, 0))
        self.pad_axes = label(body, "Sticks: -", font=MONO)
        self.pad_axes.pack(anchor="w")
        label(body, "Joint mode: R-stick Y moves, Triangle/X switch joint, Square/O speed,\n"
                    "Start = IK mode (D-pad, L-stick Y, L2/R2 fully pressed), Home = ack + calibrate.",
              fg=MUTED, font=FONT_SMALL).pack(anchor="w", pady=(6, 0))

        Checklist(right, "Test A checklist", CHECKS_A).frame.pack(fill="both", expand=True)

    def _build_test_b(self, tab):
        left, mid, right = self._columns(tab)

        frame, body = card(left, "1. Set up")
        frame.pack(fill="x", pady=(0, 12))
        label(body, "Stops arm_control_node + gamepad_input_pub and fake feedback,\n"
                    "starts arm_firmware_node. Mosquitto must be active (top right).",
              fg=MUTED, font=FONT_SMALL).pack(anchor="w", pady=(0, 8))
        button(body, "Set up test B", self.setup_test_b, accent=True).pack(anchor="w")

        frame, body = card(left, "2. Send arm_position_cmd  (radians, 'nan' = skip)")
        frame.pack(fill="x", pady=(0, 12))
        self.cmd_entries = self._joint_entries(body, ["0.1", "0.2", "0.3", "nan", "nan", "nan"])
        row = tk.Frame(body, bg=CARD)
        row.pack(fill="x")
        button(row, "Send 6 values", self.send_cmd, accent=True).pack(side="left")
        button(row, "Check 2 preset",
               lambda: self._set_entries(self.cmd_entries, ["0.1", "0.2", "0.3", "nan", "nan", "nan"])
               ).pack(side="left", padx=6)
        button(row, "Check 5: send [0.1, 0.2]", self.send_short_cmd).pack(side="left")

        frame, body = card(left, "3. Actions")
        frame.pack(fill="x")
        row = tk.Frame(body, bg=CARD)
        row.pack(fill="x")
        button(row, "Calibrate", self.calibrate).pack(side="left")
        button(row, "Acknowledge faults", self.ack_faults).pack(side="left", padx=6)
        self.calib_label = label(body, "Calibration reply: -", fg=MUTED, font=FONT_SMALL, wraplength=480)
        self.calib_label.pack(anchor="w", pady=(6, 10))
        label(body, "Broker drop (check 6), asks for your password:", fg=MUTED, font=FONT_SMALL).pack(anchor="w")
        row = tk.Frame(body, bg=CARD)
        row.pack(fill="x", pady=(4, 0))
        button(row, "Stop Mosquitto", lambda: self.broker("stop")).pack(side="left")
        button(row, "Start Mosquitto", lambda: self.broker("start")).pack(side="left", padx=6)
        self.reconnect_label = label(body, "Firmware node 'Connected to MQTT broker': 0 times", font=FONT_SMALL)
        self.reconnect_label.pack(anchor="w", pady=(6, 0))

        frame, body = card(mid, "arm_position_feedback / arm_diagnostics")
        frame.pack(fill="x", pady=(0, 12))
        self.fb_rate = label(body, "no messages yet", fg=MUTED, font=FONT_SMALL)
        self.fb_rate.pack(anchor="w")
        self.fb_cells = self._value_table(body)
        self.diag_label = label(body, "Diagnostics: -", font=FONT_SMALL)
        self.diag_label.pack(anchor="w")

        frame, body = card(mid, "MQTT  arm/can/#  (what mosquitto_sub shows)")
        frame.pack(fill="both", expand=True)
        top = tk.Frame(body, bg=CARD)
        top.pack(fill="x")
        self.tx_label = label(top, "TX frames since last action: 0", font=FONT_BOLD)
        self.tx_label.pack(side="left")
        button(top, "Clear", self.clear_mqtt).pack(side="right")
        self.totals_label = label(body, "Total: 0 tx, 0 rx", fg=MUTED, font=FONT_SMALL)
        self.totals_label.pack(anchor="w")
        tree_frame = tk.Frame(body, bg=CARD)
        tree_frame.pack(fill="both", expand=True, pady=(6, 0))
        self.tree = ttk.Treeview(tree_frame, columns=("time", "dir", "id", "motor", "payload"),
                                 show="headings", height=12)
        for col, width in (("time", 90), ("dir", 40), ("id", 60), ("motor", 110), ("payload", 260)):
            self.tree.heading(col, text=col)
            self.tree.column(col, width=width, anchor="w", stretch=(col == "payload"))
        scroll = ttk.Scrollbar(tree_frame, orient="vertical", command=self.tree.yview)
        self.tree.configure(yscrollcommand=scroll.set)
        self.tree.pack(side="left", fill="both", expand=True)
        scroll.pack(side="right", fill="y")

        Checklist(right, "Test B checklist", CHECKS_B).frame.pack(fill="both", expand=True)

    def _build_logs(self, tab):
        top = tk.Frame(tab, bg=BG)
        top.pack(fill="x", padx=4, pady=10)
        tk.Label(top, text="Show output of:", bg=BG, fg=TEXT, font=FONT).pack(side="left")
        self.log_choice = ttk.Combobox(top, values=list(PROCESSES), state="readonly", width=24)
        self.log_choice.current(0)
        self.log_choice.bind("<<ComboboxSelected>>", lambda e: self.redraw_log())
        self.log_choice.pack(side="left", padx=8)
        button(top, "Clear", self.clear_log).pack(side="left")
        tk.Label(top, text="(arm_control_node's repeated joint menu is collapsed)", bg=BG, fg=MUTED,
                 font=FONT_SMALL).pack(side="left", padx=12)
        self.log_text = tk.Text(tab, bg=CARD, fg=TEXT, font=MONO, relief="flat", wrap="none",
                                insertbackground=TEXT)
        self.log_text.pack(fill="both", expand=True, padx=4, pady=(0, 8))
        self.log_text.tag_configure("warn", foreground=WARN)
        self.log_text.tag_configure("err", foreground=RED)
        self.log_text.tag_configure("app", foreground=MUTED)

    # ------------------------------------------------------------ actions

    def toggle_process(self, name):
        proc = self.procs[name]
        proc.stop() if proc.running else proc.start()
        self.root.after(300, self.refresh_status)

    def setup_test_a(self):
        self.procs["arm_firmware_node"].stop()
        self.fake_var.set(True)
        self.apply_fake()
        self.procs["arm_control_node"].start()
        self.procs["gamepad_input_pub"].start()
        self.root.after(300, self.refresh_status)

    def setup_test_b(self):
        self.procs["arm_control_node"].stop()
        self.procs["gamepad_input_pub"].stop()
        self.fake_var.set(False)
        self.apply_fake()
        self.procs["arm_firmware_node"].start()
        self.root.after(300, self.refresh_status)

    def apply_fake(self):
        try:
            values = parse_floats(e.get() for e in self.fake_entries)
        except ValueError:
            messagebox.showerror("Fake feedback", "Each joint needs a number (or nan).")
            self.fake_var.set(False)
            values = self.node.fake_values
        self.node.fake_values = values
        self.node.fake_enabled = self.fake_var.get()
        self.refresh_status()

    def inject_press(self, name):
        self.node.send_gamepad(**{name: 1})
        self.root.after(300, self.node.send_gamepad)  # release, so the next press is a new edge

    def inject_hold(self, name, seconds):
        ticks = int(seconds * 10)

        def tick(i):
            if i < ticks:
                self.node.send_gamepad(**{name: 1})
                self.root.after(100, tick, i + 1)
            else:
                self.node.send_gamepad()

        tick(0)

    def send_cmd(self):
        try:
            values = parse_floats(e.get() for e in self.cmd_entries)
        except ValueError:
            messagebox.showerror("arm_position_cmd", "Each joint needs a number (or nan).")
            return
        self.tx_since_action = 0
        self.node.send_cmd(values)

    def send_short_cmd(self):
        self.tx_since_action = 0
        self.node.send_cmd([0.1, 0.2])

    def calibrate(self):
        self.tx_since_action = 0
        self.calib_label.config(text="Calibration reply: waiting...")
        self.node.calibrate()

    def ack_faults(self):
        self.tx_since_action = 0
        self.node.send_ack()

    def broker(self, action):
        def run():
            result = subprocess.run(["pkexec", "systemctl", action, "mosquitto"],
                                    capture_output=True, text=True)
            self.events.put(("log", "arm_firmware_node",
                             f"[app] pkexec systemctl {action} mosquitto -> exit {result.returncode}"))
        threading.Thread(target=run, daemon=True).start()

    def clear_mqtt(self):
        self.tree.delete(*self.tree.get_children())
        self.tx_since_action = self.tx_total = self.rx_total = 0

    def clear_log(self):
        self.logs[self.log_choice.get()].clear()
        self.redraw_log()

    # ------------------------------------------------------------ event handling (Tk thread only)

    def poll_events(self):
        for _ in range(500):
            try:
                event = self.events.get_nowait()
            except queue.Empty:
                break
            handler = getattr(self, f"on_{event[0]}", None)
            if handler:
                handler(*event[1:])
        self.root.after(50, self.poll_events)

    def on_cmd(self, values):
        self.counts["cmd"] += 1
        for i, (rad, deg) in enumerate(self.cmd_cells):
            if i >= len(values):
                rad.config(text="  -")
                deg.config(text="  -")
                continue
            v = values[i]
            rad.config(text=fmt(v))
            deg.config(text="   nan" if math.isnan(v) else f"{math.degrees(v):+.1f}")
            changed = (self.prev_cmd is not None and i < len(self.prev_cmd)
                       and not (math.isnan(v) and math.isnan(self.prev_cmd[i]))
                       and v != self.prev_cmd[i])
            if changed:
                rad.config(fg=FLASH)
                self.root.after(700, lambda w=rad: w.config(fg=TEXT))
        self.prev_cmd = values

    def on_feedback(self, values):
        self.counts["feedback"] += 1
        for i, (rad, deg) in enumerate(self.fb_cells):
            v = values[i] if i < len(values) else math.nan
            rad.config(text=fmt(v))
            deg.config(text="   nan" if math.isnan(v) else f"{math.degrees(v):+.1f}")

    def on_diag(self, values):
        nans = sum(1 for v in values if math.isnan(v))
        self.diag_label.config(text=f"Diagnostics: {len(values)} values, {nans} nan")

    def on_ack(self, value):
        if value:
            self.ack_true += 1
            self.ack_label.config(text=f"Fault acks (True): {self.ack_true}")

    def on_pad(self, msg):
        self.counts["pad"] += 1
        names = ["x", "o", "triangle", "square", "l1", "r1", "l2", "r2",
                 "select", "start", "home", "l3", "r3"]
        held = [n for n in names if getattr(msg, f"{n}_button")]
        self.pad_buttons.config(text="Buttons: " + (" ".join(held) if held else "-"))
        self.pad_axes.config(text=f"Sticks: L({msg.l_stick_x:+.2f},{msg.l_stick_y:+.2f})  "
                                  f"R({msg.r_stick_x:+.2f},{msg.r_stick_y:+.2f})  "
                                  f"D-pad({msg.d_pad_x:+.0f},{msg.d_pad_y:+.0f})")

    def on_calib(self, text):
        self.calib_label.config(text=f"Calibration reply: {text}")

    def on_mqtt_state(self, state):
        if state == "connected" and self.mqtt_state == "disconnected":
            self.mqtt_reconnects += 1
        self.mqtt_state = state
        self.refresh_status()

    def on_mqtt(self, topic, payload):
        parts = topic.split("/")
        direction = parts[2] if len(parts) > 3 else "?"
        can_id = parts[-1]
        motor = "?"
        if decode_can_id and topic_arb_id:
            try:
                device = decode_can_id(topic_arb_id(topic)).device_id
                motor = f"{device} {MOTOR_NAMES.get(device, '')}".strip()
            except Exception:
                pass
        if direction == "tx":
            self.tx_total += 1
            self.tx_since_action += 1
        else:
            self.rx_total += 1
        self.tx_label.config(text=f"TX frames since last action: {self.tx_since_action}")
        self.totals_label.config(text=f"Total: {self.tx_total} tx, {self.rx_total} rx")
        self.tree.insert("", 0, values=(time.strftime("%H:%M:%S"), direction, can_id, motor, payload))
        children = self.tree.get_children()
        if len(children) > 500:
            self.tree.delete(*children[500:])

    def on_log(self, name, line):
        line = ANSI.sub("", line).rstrip()
        if not line or "TERM environment variable" in line:
            return

        if name == "arm_control_node":
            if line.endswith("<- Current Joint"):
                self.joint_label.config(text=f"Current joint: {line.replace('<- Current Joint', '').strip()}")
            if "IK Mode Activated" in line:
                self.mode_label.config(text="Mode: IK")
            elif "Joint Control Activated" in line:
                self.mode_label.config(text="Mode: joint control")
            if "[WARN]" in line or "[ERROR]" in line:
                self.warn_label.config(text=f"Last warning: {line.split(']: ')[-1]}", fg=WARN)
            # the joint menu is reprinted on every gamepad message; keep only new lines
            if line in self.recent_control_lines and not line.startswith("[app]"):
                return
            self.recent_control_lines.append(line)

        if name == "arm_firmware_node" and "Connected to MQTT broker" in line:
            self.counts["fw_connect"] += 1
            self.reconnect_label.config(
                text=f"Firmware node 'Connected to MQTT broker': {self.counts['fw_connect']} times")

        stamped = f"{time.strftime('%H:%M:%S')}  {line}"
        self.logs[name].append(stamped)
        _, _, last = self.proc_widgets[name]
        last.config(text=line[-90:])
        if self.log_choice.get() == name:
            self._append_log(stamped)

    def on_exit(self, name, code):
        self.on_log(name, f"[app] exited with code {code}")
        self.refresh_status()

    def _append_log(self, line):
        tag = "err" if "[ERROR]" in line or "Traceback" in line else \
              "warn" if "[WARN]" in line else "app" if "[app]" in line else ""
        at_bottom = self.log_text.yview()[1] > 0.98
        self.log_text.insert("end", line + "\n", tag)
        if at_bottom:
            self.log_text.see("end")

    def redraw_log(self):
        self.log_text.delete("1.0", "end")
        for line in self.logs[self.log_choice.get()]:
            self._append_log(line)
        self.log_text.see("end")

    # ------------------------------------------------------------ periodic status

    def every_second(self):
        self.rates = dict(self.counts)
        for key in ("cmd", "feedback", "pad"):
            self.counts[key] = 0

        self.cmd_rate.config(text=f"{self.rates.get('cmd', 0)} msg/s")
        self.fb_rate.config(text=f"{self.rates.get('feedback', 0)} msg/s")
        if self.rates.get("pad", 0):
            self.pad_rate.config(text=f"{self.rates['pad']} msg/s")
        else:
            self.pad_rate.config(text="no messages: is gamepad_input_pub running with 2 controllers?")

        threading.Thread(target=self._check_mosquitto, daemon=True).start()
        self.refresh_status()
        self.root.after(1000, self.every_second)

    def _check_mosquitto(self):
        try:
            out = subprocess.run(["systemctl", "is-active", "mosquitto"], capture_output=True,
                                 text=True, timeout=2).stdout.strip()
        except (OSError, subprocess.TimeoutExpired):
            out = "unknown"
        self.mosquitto_state = out or "unknown"

    def refresh_status(self):
        for name, (dot, toggle, last) in self.proc_widgets.items():
            running = self.procs[name].running
            dot.config(fg=GREEN if running else MUTED)
            toggle.config(text="Stop" if running else "Start")
            if not running and not self.logs[name]:
                last.config(text="not running")

        mq_ok = self.mqtt_state == "connected"
        self.chip_mqtt.config(text=f"MQTT monitor: {self.mqtt_state}", fg=GREEN if mq_ok else WARN)
        active = self.mosquitto_state == "active"
        self.chip_mosquitto.config(text=f"Mosquitto: {self.mosquitto_state}", fg=GREEN if active else WARN)

        control = self.procs["arm_control_node"].running
        firmware = self.procs["arm_firmware_node"].running
        gamepad = self.procs["gamepad_input_pub"].running
        fake = self.node.fake_enabled

        problems = []
        if control and firmware:
            problems.append("Both arm nodes are running: not test A or B.")
        if fake and firmware:
            problems.append("Fake feedback is on while arm_firmware_node publishes its own (NaN) feedback.")
        if problems:
            self.banner.config(text="⚠  " + "  ".join(problems))
            if not self.banner.winfo_ismapped():
                self.banner.pack(fill="x", padx=18, pady=(0, 4), before=self.main)
        elif self.banner.winfo_ismapped():
            self.banner.pack_forget()

        if control and not fake and not firmware:
            self.cmd_hint.config(text="No feedback is arriving, so cur_angles stays NaN. Turn fake feedback on.")
        else:
            self.cmd_hint.config(text="")

        for b in self.inject_buttons:
            b.config(state="disabled" if gamepad else "normal")
        self.inject_note.config(text="Disabled while gamepad_input_pub runs (its messages would mix in). "
                                     "Use the real buttons." if gamepad else
                                "Publishes on gamepad_input_arm directly.")

    # ------------------------------------------------------------ shutdown

    def close(self):
        self.node.fake_enabled = False
        for proc in self.procs.values():
            proc.stop()
        deadline = time.monotonic() + 5
        while any(p.running for p in self.procs.values()) and time.monotonic() < deadline:
            time.sleep(0.1)
        self.mqtt.stop()
        self.executor.shutdown()
        self.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        self.root.destroy()


def main():
    root = tk.Tk()
    App(root)
    root.mainloop()


if __name__ == "__main__":
    main()
