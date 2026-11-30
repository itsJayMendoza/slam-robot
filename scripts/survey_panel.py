#!/usr/bin/env python3
"""Laptop control window for the robot's survey manager (stop-and-scan WiFi survey).

Pick the spacing and dwell, Plan (the points appear in RViz), then Start. Pause stops after the
current scan (or right away while driving); Resume carries on; Stop ends the session early (it is
kept, marked interrupted). Talks to the robot only through std_msgs/String, so this Jazzy window
works with the Humble robot. Started by scripts/view_survey.sh.
"""
import re
import threading
import tkinter as tk

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

SPACINGS = ("0.25", "0.5", "1.0", "1.5", "2.0")
DWELLS = ("5", "10", "15")


class Panel:
    def __init__(self, node):
        self.pub = node.create_publisher(String, "survey/command", 10)
        self.status = "waiting for the robot's survey manager..."
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "survey/status", self.on_status, latched)

        self.root = tk.Tk()
        self.root.title("WiFi survey")
        self.root.attributes("-topmost", True)
        pad = {"padx": 4, "pady": 4}

        tk.Label(self.root, text="Spacing (m)").grid(row=0, column=0, sticky="e", **pad)
        self.spacing = tk.StringVar(value="1.0")
        tk.OptionMenu(self.root, self.spacing, *SPACINGS,
                      command=lambda v: self.send(f"spacing {v}")).grid(row=0, column=1, sticky="w", **pad)
        tk.Label(self.root, text="Dwell (s)").grid(row=0, column=2, sticky="e", **pad)
        self.dwell = tk.StringVar(value="10")
        tk.OptionMenu(self.root, self.dwell, *DWELLS,
                      command=lambda v: self.send(f"dwell {v}")).grid(row=0, column=3, sticky="w", **pad)

        tk.Label(self.root, text="Session label").grid(row=1, column=0, sticky="e", **pad)
        self.label_var = tk.StringVar()
        tk.Entry(self.root, textvariable=self.label_var, width=22).grid(row=1, column=1, columnspan=2,
                                                                         sticky="we", **pad)
        tk.Button(self.root, text="Set", command=lambda: self.send(f"label {self.label_var.get().strip()}")
                  ).grid(row=1, column=3, sticky="w", **pad)

        buttons = [("Plan", "plan", None), ("Start", "start", "#2e7d32"), ("Pause", "pause", "#ef6c00"),
                   ("Resume", "resume", None), ("Stop", "stop", "#c62828")]
        bar = tk.Frame(self.root)
        bar.grid(row=2, column=0, columnspan=4, **pad)
        for text, cmd, color in buttons:
            b = tk.Button(bar, text=text, width=8, command=lambda c=cmd: self.send(c))
            if color:
                b.configure(bg=color, fg="white", activebackground=color, activeforeground="white")
            b.pack(side="left", padx=3)

        self.label = tk.Label(self.root, text=self.status, anchor="w", justify="left",
                              wraplength=520, font=("TkDefaultFont", 10, "bold"))
        self.label.grid(row=3, column=0, columnspan=4, sticky="we", **pad)
        tk.Label(self.root, text="RViz: grey = to do, green = now, blue = scanned, red = inaccessible",
                 fg="#555").grid(row=4, column=0, columnspan=4, **pad)
        self.root.after(200, self.refresh)

    def send(self, cmd):
        self.pub.publish(String(data=cmd))

    def on_status(self, msg):
        self.status = msg.data

    def refresh(self):
        if not rclpy.ok():
            self.root.destroy()
            return
        self.label.configure(text=self.status.replace(" | ", "\n"))
        m = re.search(r"spacing ([\d.]+) m \| dwell ([\d.]+) s", self.status)
        if m:                                    # follow the robot's values (e.g. set at launch)
            sp = f"{float(m.group(1)):g}"
            sp = next((s for s in SPACINGS if float(s) == float(sp)), sp)
            if self.spacing.get() != sp:
                self.spacing.set(sp)
            dw = f"{float(m.group(2)):g}"
            if self.dwell.get() != dw:
                self.dwell.set(dw)
        self.root.after(300, self.refresh)


def spin(node):
    try:
        rclpy.spin(node)
    except Exception:           # shut down from outside (SIGTERM / Ctrl+C)
        pass


def main():
    rclpy.init()
    node = rclpy.create_node("survey_panel")
    panel = Panel(node)
    threading.Thread(target=spin, args=(node,), daemon=True).start()
    try:
        panel.root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
