"""Timing board: a Raspberry Pi Pico with MicroPython. Copy this file to the board as main.py.

Every GPS second it starts a row of evenly spaced pulses for the radar and the camera. The pulses come from the
chip's own pulse hardware (PIO), which waits for the edge of the GPS pulse, so no program delay can move them.
Over USB it reports each GPS second as "S,number,microseconds" and each trigger as "T,number,microseconds".

Not yet run on a board. Check every output with an oscilloscope before you connect a sensor.
"""

import time

import rp2
from machine import Pin, Timer

PPS_PIN = 2  # in: Timepulse of the RTK receiver, 3.3 V, one pulse a second, shorter than 0.9 s
RADAR_PIN = 3  # out: SYNC_IN of the radar, J5 pin 9
CAMERA_PIN = 4  # out: trigger input of the camera. Must be the pin after RADAR_PIN
READY_PIN = 5  # in: PGOOD of the radar, J5 pin 14. The radar must not be driven before it has power

RATE = 10  # pulses per second; must match rate_hz in the settings of rig-sensors, at most 30
CAMERA_US = 1000  # length of the camera's pulse. The radar's is 1 us; its limits are 25 ns and 4 us

CLOCK = 10_000_000  # steps per second of the pulse hardware
FIXED = 19  # steps of each round that are not spent in the two waiting loops
HOLD = CAMERA_US * CLOCK // 1_000_000
GAP = CLOCK // RATE - HOLD - FIXED


@rp2.asm_pio(set_init=(rp2.PIO.OUT_LOW, rp2.PIO.OUT_LOW))
def pulses():
    pull()
    mov(isr, osr)  # how long the camera's pulse lasts
    pull()  # how long to wait for the next pulse
    wrap_target()
    wait(0, pin, 0)
    wait(1, pin, 0)  # the GPS second begins
    set(x, RATE - 1)
    label("pulse")
    set(pins, 0b11)[9]  # both on; the radar's stays on for 10 steps = 1 us
    set(pins, 0b10)
    irq(rel(0))
    mov(y, isr)
    label("hold")
    jmp(y_dec, "hold")
    set(pins, 0b00)
    jmp(x_dec, "gap")
    wrap()  # after the last pulse, wait for the next GPS second
    label("gap")
    mov(y, osr)
    label("wait")
    jmp(y_dec, "wait")
    jmp("pulse")


class Reporter:
    """Notes pulses when they happen, and sends them when there is time."""

    def __init__(self):
        self.size = 64
        self.kinds = bytearray(self.size)
        self.when = [0] * self.size
        self.numbers = [0] * self.size
        self.put = self.sent = 0
        self.seconds = self.triggers = 0
        self.total = 0
        self.last = time.ticks_us()

    def now(self):
        """Microseconds since the start. The chip's own counter begins again every 18 minutes.

        Only interrupt handlers may call this: they take turns, so none sees half-changed numbers.
        """
        ticks = time.ticks_us()
        self.total += time.ticks_diff(ticks, self.last)
        self.last = ticks
        return self.total

    def note(self, kind, number):
        i = self.put % self.size
        self.kinds[i], self.numbers[i], self.when[i] = kind, number, self.now()
        self.put += 1

    def second(self, _pin):
        self.note(83, self.seconds)  # S
        self.seconds += 1

    def trigger(self, _machine):
        self.note(84, self.triggers)  # T
        self.triggers += 1

    def send(self):
        while self.sent < self.put:
            i = self.sent % self.size
            print(f"{chr(self.kinds[i])},{self.numbers[i]},{self.when[i]}")
            self.sent += 1


def main():
    pps, ready = Pin(PPS_PIN, Pin.IN, Pin.PULL_DOWN), Pin(READY_PIN, Pin.IN, Pin.PULL_DOWN)
    print(f"# timing board, {RATE} pulses a second")
    while not ready.value():
        time.sleep_ms(100)
    report = Reporter()
    machine = rp2.StateMachine(0, pulses, freq=CLOCK, in_base=pps, set_base=Pin(RADAR_PIN))
    machine.irq(report.trigger)
    pps.irq(report.second, Pin.IRQ_RISING)
    keep = Timer(period=60_000, callback=lambda _t: report.now())  # counts on while there are no pulses
    machine.put(HOLD)
    machine.put(GAP)
    machine.active(1)
    while keep:
        report.send()
        time.sleep_ms(1)


if __name__ == "__main__":
    main()
