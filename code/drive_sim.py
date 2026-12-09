"""
drive_sim.py: a Python copy of the car's throttle and brake logic.

The real logic runs on an Arduino Nano (rc_relay_drive_nano.ino). This file
copies the same state machine line for line, feeds it a scripted left stick,
and checks the safety rules. It runs on a laptop with no car attached.

Run:   python drive_sim.py
Needs: matplotlib  (pip install matplotlib)
Makes: drive_sim.png and prints PASS or FAIL for each safety rule.
"""

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# ---- Same numbers as the Nano sketch ----
ARM_US = 1100             # stick below this counts as fully down, for arming
BRAKE_US = 1150           # below this the brake goes on
THR_ON_US = 1600          # above this the throttle relay closes
THR_OFF_US = 1550         # below this it opens again (the gap stops chatter)
BRAKE_LEAD_MS = 50        # brake releases this long before the throttle closes
SIGNAL_TIMEOUT_MS = 100   # no pulse for this long means signal lost
ARM_HOLD_MS = 1000        # hold the stick down this long to arm
VCC_ARM_MV = 4600         # only arm with a healthy supply
VCC_LOW_MV = 4500         # disarm if the supply sags this far


class Car:
    """The Nano's loop() as a Python class. step() is one pass of the loop."""

    def __init__(self):
        self.state = "LOST"
        self.armed = False
        self.braked = True      # brake relay coil off = brake on
        self.thr_on = False     # throttle relay coil off = motor off
        self.brake_released_ms = 0
        self.down_since = 0
        self.vcc_mv = 5000      # the Nano measures its supply every 200 ms
        self.last_print_ms = 0
        self.log = []

    def set_throttle(self, on):
        self.thr_on = on

    def set_brake(self, on):
        if on:
            self.set_throttle(False)   # throttle always opens before the brake drops in
        if on == self.braked:
            return
        self.braked = on
        if not on:
            self.brake_released_ms = self.now

    def step(self, now_ms, pulse_us, last_pulse_ms, vcc_now_mv):
        self.now = now_ms
        signal_ok = last_pulse_ms is not None and now_ms - last_pulse_ms < SIGNAL_TIMEOUT_MS

        vcc_mv = self.vcc_mv     # decisions use the last reading, like the Nano

        if not signal_ok:
            if self.armed:
                self.log.append((now_ms, "SIGNAL LOST: brake on, disarmed"))
            self.set_brake(True)
            self.armed = False
            self.down_since = 0
            self.state = "LOST"
        elif self.armed and vcc_mv < VCC_LOW_MV:
            self.log.append((now_ms, "SUPPLY LOW: brake on, disarmed"))
            self.set_brake(True)
            self.armed = False
            self.down_since = 0
            self.state = "WAITING"
        elif not self.armed:
            self.set_brake(True)
            self.state = "WAITING"
            if pulse_us < ARM_US and vcc_mv >= VCC_ARM_MV:
                if self.down_since == 0:
                    self.down_since = now_ms
                if now_ms - self.down_since >= ARM_HOLD_MS:
                    self.armed = True
                    self.log.append((now_ms, "ARMED"))
            else:
                self.down_since = 0
        elif pulse_us < BRAKE_US:
            self.set_brake(True)
            self.state = "BRAKING"
        else:
            self.set_brake(False)
            want = pulse_us > THR_OFF_US if self.thr_on else pulse_us > THR_ON_US
            if want and now_ms - self.brake_released_ms >= BRAKE_LEAD_MS:
                self.set_throttle(True)
            if not want:
                self.set_throttle(False)
            self.state = "DRIVING" if self.thr_on else "COAST"

        if now_ms - self.last_print_ms >= 200:   # same 200 ms supply check as the sketch
            self.last_print_ms = now_ms
            self.vcc_mv = vcc_now_mv


# ---- The test drive: (start ms, stick pulse in us or None for no signal, Nano supply in mV) ----
SCRIPT = [
    (0,     1500, 5000),   # transmitter on, stick in the middle: must not arm
    (1500,  1000, 5000),   # stick fully down for 1.5 s: arms after 1 s
    (3000,  1400, 5000),   # stick low: brake off, coast
    (4000,  1800, 5000),   # stick up: full throttle after the 50 ms brake lead
    (5500,  1570, 5000),   # stick between OFF and ON: throttle stays on (no chatter)
    (6200,  1500, 5000),   # stick below the middle: coast
    (7000,  1000, 5000),   # stick fully down: brake
    (7800,  1800, 5000),   # throttle again
    (8800,  None, 5000),   # receiver signal lost
    (9600,  1800, 5000),   # signal back, stick still up: must stay disarmed
    (10600, 1000, 5000),   # stick down 1 s: arm again
    (12000, 1800, 5000),   # throttle
    (13000, 1800, 4400),   # supply sags: must cut out and disarm
    (14000, 1000, 5000),   # stick down to end the run
]
END_MS = 15000


def stick_at(t):
    current = SCRIPT[0]
    for row in SCRIPT:
        if row[0] <= t:
            current = row
    return current[1], current[2]


def run():
    car = Car()
    t_hist, pulse_hist, brake_hist, thr_hist, state_hist = [], [], [], [], []
    last_pulse = None
    for t in range(END_MS):
        pulse, vcc = stick_at(t)
        if pulse is not None and t % 20 == 0:    # the receiver sends a pulse every 20 ms
            last_pulse = t
            held_pulse = pulse
        p = pulse if pulse is not None else (held_pulse if last_pulse is not None else 0)
        car.step(t, p, last_pulse, vcc)
        t_hist.append(t / 1000)
        pulse_hist.append(pulse if pulse is not None else float("nan"))
        brake_hist.append(1 if car.braked else 0)
        thr_hist.append(1 if car.thr_on else 0)
        state_hist.append(car.state)
    return car, t_hist, pulse_hist, brake_hist, thr_hist, state_hist


def check(car, t, pulse, brake, thr, state):
    ms = lambda s: int(round(s * 1000))
    results = []

    # 1. Throttle and brake are never on together.
    results.append(("Throttle never closes while the brake is on",
                    all(not (b and th) for b, th in zip(brake, thr))))

    # 2. The car stays off until the stick is held down for a full second.
    first_thr = next(i for i, th in enumerate(thr) if th)
    results.append(("No throttle before arming", t[first_thr] >= 4.0))
    arm_time = next(tm for tm, msg in car.log if msg == "ARMED")
    results.append(("Arms 1 s after the stick goes down", arm_time == 2500))

    # 3. The brake releases 50 ms before the throttle closes.
    rise = [i for i in range(1, len(thr)) if thr[i] and not thr[i - 1]]
    brake_off = [i for i in range(1, len(brake)) if not brake[i] and brake[i - 1]]
    lead_ok = all(r - max(b for b in brake_off if b <= r) >= BRAKE_LEAD_MS for r in rise)
    results.append(("Brake releases at least 50 ms before throttle", lead_ok))

    # 4. Throttle stays on between 1550 and 1600 us (no chatter).
    results.append(("No chatter between OFF and ON thresholds",
                    all(thr[i] for i in range(ms(5.6), ms(6.2)))))

    # 5. Signal loss cuts the motor within 100 ms and disarms.
    lost_off = next(i for i in range(ms(8.8), len(thr)) if not thr[i])
    results.append(("Signal loss cuts throttle within 100 ms", lost_off - ms(8.8) <= SIGNAL_TIMEOUT_MS))
    results.append(("Stays disarmed when signal returns with stick up",
                    not any(thr[i] for i in range(ms(9.6), ms(10.6)))))

    # 6. A sagging supply cuts the motor right away.
    sag_off = next(i for i in range(ms(13.0), len(thr)) if not thr[i])
    results.append(("Low supply cuts throttle within 200 ms", sag_off - ms(13.0) <= 201))
    return results


def plot(t, pulse, brake, thr, state):
    fig, ax = plt.subplots(3, 1, figsize=(10, 6.5), sharex=True,
                           gridspec_kw={"height_ratios": [2.2, 1, 1]})
    ax[0].plot(t, pulse, color="#1f3c88", lw=1.8)
    for y, name in [(ARM_US, "arm"), (BRAKE_US, "brake"), (THR_OFF_US, "throttle off"), (THR_ON_US, "throttle on")]:
        ax[0].axhline(y, color="#999", lw=0.8, ls="--")
        ax[0].text(15.05, y, name, va="center", fontsize=8, color="#555")
    ax[0].set_ylabel("Left stick (us)")
    ax[0].set_ylim(900, 1950)
    ax[0].set_title("Simulated test drive of the Nano's throttle and brake logic")
    ax[0].axvspan(8.8, 9.6, color="#f4cccc", lw=0)
    ax[0].text(9.2, 1880, "signal lost", ha="center", fontsize=8)
    ax[0].axvspan(13.0, 14.0, color="#fde9b0", lw=0)
    ax[0].text(13.5, 1880, "supply sag", ha="center", fontsize=8)

    ax[1].fill_between(t, brake, step="post", color="#c0392b", alpha=0.8)
    ax[1].set_ylabel("Brake on")
    ax[1].set_yticks([0, 1])
    ax[2].fill_between(t, thr, step="post", color="#27ae60", alpha=0.8)
    ax[2].set_ylabel("Motor on")
    ax[2].set_yticks([0, 1])
    ax[2].set_xlabel("Time (s)")
    for a in ax:
        a.spines[["top", "right"]].set_visible(False)
    fig.tight_layout()
    fig.savefig("drive_sim.png", dpi=130)


if __name__ == "__main__":
    car, t, pulse, brake, thr, state = run()
    for tm, msg in car.log:
        print(f"{tm / 1000:6.2f} s  {msg}")
    print()
    all_ok = True
    for name, ok in check(car, t, pulse, brake, thr, state):
        print(("PASS  " if ok else "FAIL  ") + name)
        all_ok &= ok
    plot(t, pulse, brake, thr, state)
    print("\nSaved drive_sim.png")
    print("All safety rules hold." if all_ok else "Some rules failed.")
