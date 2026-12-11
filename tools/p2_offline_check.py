"""P2 offline validation: chassis-heading vs chassis-fixed, recovery time after a tangent jump."""
import math

DT = 0.02
T_END = 6.0
JUMP_T = 1.5


def wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a < -math.pi:
        a += 2 * math.pi
    return a


class Axis:
    """first-order rate loop with rate limit"""

    def __init__(self, tau, max_rate, init=0.0):
        self.x = init
        self.rate = 0.0
        self.tau = tau
        self.max_rate = max_rate

    def step(self, cmd_rate):
        cmd_rate = max(-self.max_rate, min(self.max_rate, cmd_rate))
        a = DT / (self.tau + DT)
        self.rate += (cmd_rate - self.rate) * a
        self.x = wrap(self.x + self.rate * DT)


def run(name, jump, chassis_heading):
    ch = Axis(0.20, 0.8)          # chassis yaw
    gb = Axis(0.08, 2.0, -math.pi / 2)   # gimbal joint
    errs, joints = [], []
    recover = None
    inside_since = None
    for k in range(int(T_END / DT)):
        t = k * DT
        theta = 0.0 if t < JUMP_T else jump
        # chassis heading controller
        if chassis_heading:
            e = wrap(theta - ch.x)
            cmd = 0.0 if abs(e) < 0.05 else max(-0.8, min(0.8, 1.0 * e))
            ch.step(cmd)
        axis = wrap(ch.x + gb.x + math.pi / 2)
        gb.step(5.0 * wrap(theta - axis))
        err = abs(math.degrees(wrap(theta - wrap(ch.x + gb.x + math.pi / 2))))
        errs.append(err)
        joints.append(math.degrees(gb.x))
        # recovery: back inside 5 deg and stay 0.25 s
        if t >= JUMP_T:
            if err < 5.0:
                if inside_since is None:
                    inside_since = t
                elif recover is None and t - inside_since >= 0.25:
                    recover = t - JUMP_T
            else:
                inside_since = None
    seg = [e for k, e in enumerate(errs) if k * DT >= JUMP_T]
    s = sorted(seg)
    print("%-26s peak %5.1f | P95 %5.1f | median %4.1f | recover(+-5deg) %5.2f s | joint range [%+5.0f, %+5.0f]"
          % (name, max(seg), s[int(len(s) * 0.95)], s[len(s) // 2],
             recover if recover is not None else -1, min(joints), max(joints)))


print("P2 offline check (chassis tau=0.2s/0.8radps, gimbal tau=0.08s/2.0radps)\n")
for jump, label in ((math.pi / 2, "90deg"), (math.pi, "180deg")):
    run("chassis HEADING %s" % label, jump, True)
    run("chassis FIXED   %s" % label, jump, False)
    print()
