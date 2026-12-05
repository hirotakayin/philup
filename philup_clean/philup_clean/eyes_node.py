#!/usr/bin/env python3
"""
eyes_node: controls the PhilUp NeoPixel eyes (GPIO 18).

Listens on /eyes (std_msgs/String). Send one of:
    party, searching, ramp, lowbattery, lost, off

Must run as root (NeoPixels on GPIO 18 need /dev/mem).
Test:  ros2 topic pub --once /eyes std_msgs/msg/String "{data: party}"
"""
import threading

import board
import neopixel
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

NUM_PIXELS = 14          # two 7-LED eyes (indexes 0-13)
pixels = neopixel.NeoPixel(board.D18, NUM_PIXELS, brightness=0.5,
                           auto_write=False)

cyan = (0, 255, 255)
green = (0, 255, 10)
yellow = (255, 120, 0)
red = (255, 0, 10)
off = (0, 0, 0)

lefteye = [0, 1, 2, 3, 6]
righteye = [7, 8, 9, 12, 13]
outer1 = [1, 2, 3, 4, 5, 6]
outer2 = [8, 9, 10, 11, 12, 13]

changed = threading.Event()   # set when a new pattern is chosen


def wait(seconds):
    """Sleep, but return True right away if the pattern was changed."""
    return changed.wait(seconds)


def colorwheel(pos):
    pos &= 255
    if pos < 85:
        return (255 - pos * 3, pos * 3, 0)
    if pos < 170:
        pos -= 85
        return (0, 255 - pos * 3, pos * 3)
    pos -= 170
    return (pos * 3, 0, 255 - pos * 3)


def rainbow():
    while True:
        for j in range(255):
            for i in range(NUM_PIXELS):
                pixels[i] = colorwheel((i * 256 // NUM_PIXELS) + j)
            pixels.show()
            if wait(0.01):
                return


def blink_eyes(color, delay):
    while True:
        pixels.fill(off)
        for i in lefteye + righteye:
            pixels[i] = color
        pixels.show()
        if wait(delay):
            return
        pixels.fill(off)
        pixels.show()
        if wait(0.75):
            return


def searching():
    blink_eyes(cyan, 4)


def lowbattery():
    blink_eyes(yellow, 4)


def ramp():
    pixels.fill(green)
    pixels.show()
    wait(None)


def fade_buffer(fade_amount):
    for i in range(NUM_PIXELS):
        r, g, b = pixels[i]
        pixels[i] = (r * fade_amount // 255,
                     g * fade_amount // 255,
                     b * fade_amount // 255)


def lost():
    pixels.fill(off)
    while True:
        for i in range(6):
            fade_buffer(70)
            pixels[outer1[i]] = red
            pixels[outer2[i]] = red
            pixels.show()
            if wait(0.09):
                return


def all_off():
    pixels.fill(off)
    pixels.show()
    wait(None)


PATTERNS = {
    "party": rainbow,
    "searching": searching,
    "ramp": ramp,
    "lowbattery": lowbattery,
    "lost": lost,
    "off": all_off,
}


class EyesNode(Node):
    def __init__(self):
        super().__init__("eyes_node")
        self.current = all_off
        self.running = True
        # LEDs keep their last colours when a previous run died, so actually
        # clear them instead of just assuming they are off
        pixels.fill(off)
        pixels.show()
        # default QoS so any publisher (adapter, app, ros2 topic pub) works
        self.create_subscription(String, "eyes", self.on_eyes, 10)
        self.thread = threading.Thread(target=self.animate, daemon=True)
        self.thread.start()
        self.get_logger().info("Eyes ready, listening on /eyes")

    def on_eyes(self, msg):
        name = msg.data.strip().lower()
        if name not in PATTERNS:
            self.get_logger().warn(f"Unknown eye pattern '{msg.data}'")
            return
        # don't restart an animation that's already showing, but always
        # honour "off" so it works even if the LEDs got out of sync
        if PATTERNS[name] is self.current and name != "off":
            return
        self.get_logger().info(f"Eyes -> {name}")
        self.current = PATTERNS[name]
        changed.set()

    def animate(self):
        while self.running:
            changed.clear()
            self.current()

    def stop(self):
        self.running = False
        self.current = all_off
        changed.set()
        # let the animation thread finish its frame before blanking, or it
        # can repaint the LEDs after we turn them off
        self.thread.join(timeout=1.0)
        pixels.fill(off)
        pixels.show()


def main():
    rclpy.init()
    node = EyesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
