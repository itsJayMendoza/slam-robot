#!/usr/bin/env python3
"""Laptop control window for the robot's patrol node (slam_robot_waypoints patrol).

Add points in RViz with "2D Goal Pose" (click and drag an arrow on the map), then Start here.
Loop repeats the route until Stop. Talks to the robot only through std_msgs/String, so this Jazzy
window works with the Humble robot. Started by scripts/view_navigation.sh.
"""
import threading
import tkinter as tk

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class Panel:
    def __init__(self, node):
        self.node = node
        self.pub = node.create_publisher(String, "patrol/command", 10)
        self.status = "waiting for the robot's patrol node..."
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, "patrol/status", self.on_status, latched)

        self.root = tk.Tk()
        self.root.title("Patrol")
        self.root.attributes("-topmost", True)
        pad = {"padx": 4, "pady": 4}
        tk.Label(self.root, text="Add points in RViz: \"2D Goal Pose\", click and drag an arrow",
                 fg="#555").grid(row=0, column=0, columnspan=4, **pad)
        buttons = [("Start", "start", "#2e7d32"), ("Stop", "stop", "#c62828"),
                   ("Undo last", "undo", None), ("Clear all", "clear", None)]
        for col, (text, cmd, color) in enumerate(buttons):
            b = tk.Button(self.root, text=text, width=10, command=lambda c=cmd: self.send(c))
            if color:
                b.configure(bg=color, fg="white", activebackground=color, activeforeground="white")
            b.grid(row=1, column=col, **pad)
        self.loop = tk.BooleanVar(value=False)
        tk.Checkbutton(self.root, text="Loop (repeat until Stop)", variable=self.loop,
                       command=lambda: self.send("loop_on" if self.loop.get() else "loop_off")
                       ).grid(row=2, column=0, columnspan=4, sticky="w", **pad)
        self.label = tk.Label(self.root, text=self.status, anchor="w", justify="left",
                              wraplength=460, font=("TkDefaultFont", 10, "bold"))
        self.label.grid(row=3, column=0, columnspan=4, sticky="we", **pad)
        self.root.after(200, self.refresh)

    def send(self, cmd):
        self.pub.publish(String(data=cmd))

    def on_status(self, msg):
        self.status = msg.data

    def refresh(self):
        if not rclpy.ok():          # Ctrl+C or the viewer closing RViz: close the window too
            self.root.destroy()
            return
        self.label.configure(text=self.status)
        if "| loop on |" in self.status and not self.loop.get():
            self.loop.set(True)
        elif "| loop off |" in self.status and self.loop.get():
            self.loop.set(False)
        self.root.after(200, self.refresh)


def spin(node):
    try:
        rclpy.spin(node)
    except Exception:           # shut down from outside (SIGTERM / Ctrl+C)
        pass


def main():
    rclpy.init()
    node = rclpy.create_node("patrol_panel")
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
