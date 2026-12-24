# RustyJolt (https://github.com/kkuzar/RustyJolt)
# SPDX-FileCopyrightText: 2026 kuzar
# SPDX-License-Identifier: MIT
#
# Writes a random scene of cars: python3 -I oracle/scenes/random_cars.py SEED OUT.scene [x]
# x adds odd settings. C++ asserts on some of them (shares of the torque that do not add up to 1), but no body gets NaN:
# a friction curve with values below 0, a wheel with an inertia of 0.01 or less and a clutch of strength 1e9 give NaN. So the curves
# stay at 0 or above, the inertia of a wheel in 0.05 to 100 and the strength of a clutch at 1e5 at most.
# Negative friction is not generated, because no scene can give it a meaning. CarClutch.scene has the huge clutch.
import random, sys

r = random.Random(int(sys.argv[1]))
U = r.uniform
C = r.choice
X = len(sys.argv) > 3 and sys.argv[3] == 'x'
def f(x): return "%.5g" % x

def curve(x_max):
    n = C([0, 1, 2, 3, 4])
    xs = sorted(C([0, U(0, x_max)]) for _ in range(n))
    return "%d %s" % (n, " ".join("%s %s" % (f(x), f(C([0, U(0, 2)]))) for x in xs))

def wheel(x, z, front):
    y = U(-0.3, -0.1)
    common = []
    if r.random() < 0.2: common.append("force_point %s %s %s" % (f(x * U(0.7, 1.1)), f(U(-0.4, 0)), f(z * U(0.7, 1.1))))
    if r.random() < 0.3:
        lo = U(0.05, 0.4)
        common.append("suspension %s %s %s" % (f(lo), f(lo + U(0, 0.5)), f(C([0, U(0, 0.2)]))))
    if r.random() < 0.3: common.append("radius " + f(C([U(0.2, 0.6)] + ([0.02, 1.5] if X else []))))
    if r.random() < 0.3: common.append("width " + f(U(0.05, 0.4)))
    if r.random() < 0.3: common.append("frequency %s %s" % (f(U(0.8, 4)), f(U(0.05, 1))))
    words = ["steer " + f(U(-0.9, 0.9) if front else C([0, U(-0.2, 0.2)]))]
    if r.random() < 0.3: words.append("inertia " + f(C([U(0.05, 3), U(5, 30)] + ([0.5, 100] if X else []))))
    if r.random() < 0.3: words.append("damping " + f(C([0, U(0, 2), U(20, 200)])))
    if r.random() < 0.3: words.append("longitudinal " + curve(1.5))
    if r.random() < 0.3: words.append("lateral " + curve(40))
    if r.random() < 0.3: words.append("brake " + f(C([0, U(0, 5000)])))
    if r.random() < 0.3: words.append("handbrake " + f(C([0, U(0, 8000)])))
    return "wheel %s %s %s %s -- %s" % (f(x), f(y), f(z), " ".join(common), " ".join(words))

def vehicle(body):
    out = [wheel(x, z, z > 0) for x, z in ((0.9, 1.4), (-0.9, 1.4), (0.9, -1.4), (-0.9, -1.4))]
    num_wheels = 4
    if r.random() < 0.15:
        out += [wheel(0.9, 0, False), wheel(-0.9, 0, False)]
        num_wheels = 6
    min_rpm = C([0, U(100, 2000)])
    max_rpm = min_rpm + U(2500, 7000)
    if r.random() < 0.5:
        out.append("controller engine %s %s %s %s %s" % (f(U(0, 3000)), f(min_rpm), f(max_rpm), f(U(0.05, 3)), f(C([0, U(0, 1), U(0, 80)]))))
    else:
        min_rpm, max_rpm = 1000, 6000
    down = U(min_rpm + 100, max_rpm * 0.6)
    up = U(down + 100, max_rpm - 10) if down + 200 < max_rpm else down + 1
    manual = r.random() < 0.3
    out.append("controller transmission %s %s %s %s %s %s %s" % ("manual" if manual else "auto", f(C([0, U(0, 0.6)])), f(C([0, U(0, 0.4)])),
        f(C([0, U(0, 0.6)])), f(up), f(down), f(C([U(0.1, 5), U(5, 100)] + ([1e4, 5e4, 1e5] if X else [])))))
    gears, reverse = r.randint(1, 5), r.randint(1, 2)
    out.append("controller gears %d %s" % (gears, " ".join(f(U(0.3, 4)) for _ in range(gears))))
    out.append("controller reverse %d %s" % (reverse, " ".join(f(-U(0.3, 4)) for _ in range(reverse))))
    n = C([0, 1, 1, 2, 2, 3])
    shares = {0: [], 1: [1], 2: C([[0.5, 0.5], [0.25, 0.75], [1, 0]]), 3: [0.5, 0.25, 0.25]}[n]
    free = list(range(num_wheels))
    r.shuffle(free)
    lefts = [free.pop() for _ in shares]
    if X and shares and r.random() < 0.3: lefts[-1] = r.randrange(num_wheels)
    if X and r.random() < 0.2: shares = [s * U(0.3, 2) for s in shares]
    for left, share in zip(lefts, shares):
        right = free.pop() if free and r.random() > 0.15 else -1
        if right != -1 and r.random() < 0.15: left = -1
        out.append("controller differential %d %d %s %s %s %s" % (left, right, f(U(0.3, 8)), f(C([0, 1, 0.5, U(0, 1)])),
            C(["3.4028235e38", "1.4", "1.01", f(U(1.01, 10))]), f(share)))
    if r.random() < 0.1: out.append("controller differential -1 -1 3 0.5 1.4 0.7")
    if r.random() < 0.6: out.append("controller limited_slip " + C(["3.4028235e38", "1.01", f(U(1.01, 5))]))
    if r.random() < 0.5: out += ["anti_roll 0 1 " + f(U(0, 5000)), "anti_roll 2 3 " + f(U(0, 5000))]
    tester = C(["ray 1", "ray 1", "sphere 1 0.05", "sphere 1 0.2", "cylinder 1 0.1", "cylinder 1 0"])
    every = " every %d %d" % (r.randint(0, 4), r.randint(0, 4)) if r.random() < 0.25 else ""
    out.append("vehicle %d wheeled %s%s" % (body, tester, every))
    return out, manual, gears, reverse

def drive(v, manual, gears, reverse):
    forward = C([1, 1, 1, -1, 0, U(-1, 1)])
    line = "vehicle_input %d %s %s %s %s" % (v, f(forward), f(C([0, 0, 1, -1, U(-1, 1)])), f(C([0, 0, 0, 1, U(0, 1)])), f(C([0, 0, 0, 1, U(0, 1)])))
    if manual:
        line += " %d %s" % (C([1, 1, 2, 0, -1, r.randint(-reverse, gears)]) if gears > 1 else C([1, 0, -1]), f(C([1, 1, 0, U(0, 1)])))
    return line

steps = 600
lines = ["steps %d" % steps, "hashes", "add static box 300 1 300 0.05  0 -1 0"]
for i in range(30):
    x, z = U(-4, 44), U(-20, 40)
    lines.append("add %s box %s %s %s 0.02  %s %s %s" % (C(["static", "static", "dynamic"]), f(U(0.1, 1.5)), f(U(0.03, 0.4)), f(U(0.1, 2)), f(x), f(U(0, 0.3)), f(z)))
cars = 6
for i in range(cars):
    extra = ""
    if r.random() < 0.3: extra += "  velocity %s %s %s" % (f(U(-5, 5)), f(U(-2, 2)), f(U(-15, 15)))
    if r.random() < 0.15: extra += "  angular_velocity %s %s %s" % (f(U(-3, 3)), f(U(-3, 3)), f(U(-3, 3)))
    lines.append("add dynamic offset_center_of_mass 0 %s 0 box 0.9 0.2 2 0.05  %s %s 0%s" % (f(U(-0.4, 0)), f(8 * i), f(U(1, 2.5)), extra))
info = []
for i in range(cars):
    out, *rest = vehicle(31 + i)
    lines += out
    info.append(rest)
for v in range(cars):
    lines.append(drive(v, *info[v]))
    if r.random() < 0.2: lines.append("vehicle_input %d tire %s" % (v, f(U(0, 10))))
step = 0
saved = False
while True:
    step += r.randint(5, 80)
    if step >= steps: break
    lines.append("step %d" % step)
    for _ in range(r.randint(1, 5)):
        k = r.random()
        v = r.randrange(cars)
        if k < 0.65: lines += [drive(v, *info[v]), "activate %d" % (31 + v)]
        elif k < 0.72: lines.append("save"); saved = True
        elif k < 0.79 and saved: lines.append("restore")
        elif k < 0.84: lines.append(C(["time_step 0.0333333333 2", "time_step 0.0166666667 1", "time_step 0.0083333333 1", "time_step 0.05 1"]))
        elif k < 0.88: lines.append("velocity %d %s 0 %s" % (31 + v, f(U(-10, 10)), f(C([U(-20, 20), 0, U(-90, 90)]))))
        elif k < 0.92: lines.append("vehicle_input %d tire %s" % (v, f(U(0, 10))))
        else: lines.append("deactivate %d" % (31 + v))
open(sys.argv[2], "w").write("\n".join(lines) + "\n")
