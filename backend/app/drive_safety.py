"""Monotonic command arbitration, used by the separate vehicle-side worker."""
import math
import secrets
import time


COMMAND_TIMEOUT = 0.25  # 50 ms budget for scheduling and publication.
ZERO = (0.0, 0.0)


class DriveSafety:
    def __init__(self, motion_allowed, clock=time.monotonic, *,
                 nav_allowed=False, max_linear=0.15, max_angular=0.4):
        self.motion_allowed = motion_allowed
        self.nav_allowed = nav_allowed
        self.max_linear = max(0.0, float(max_linear))
        self.max_angular = max(0.0, float(max_angular))
        self.clock = clock
        self.healthy = self.estopped = False
        self.revoke()

    def revoke(self):
        self.lease = self.challenge = None
        self.deadline = 0.0
        self.velocity = ZERO
        self.nav_deadline = 0.0
        self.nav_velocity = ZERO

    def health(self, healthy):
        self.healthy = healthy
        if not healthy:
            self.revoke()

    def nav_input(self, linear, angular):
        if (not self.nav_allowed or not self.healthy or self.estopped
                or not all(math.isfinite(value) for value in (linear, angular))):
            self.nav_deadline = 0.0
            self.nav_velocity = ZERO
            return
        self.nav_velocity = (
            max(-self.max_linear, min(self.max_linear, float(linear))),
            max(-self.max_angular, min(self.max_angular, float(angular))),
        )
        self.nav_deadline = self.clock() + COMMAND_TIMEOUT

    def output(self):
        now = self.clock()
        if self.lease and now >= self.deadline:
            self.lease = self.challenge = None
            self.deadline = 0.0
            self.velocity = ZERO
        if self.nav_deadline and now >= self.nav_deadline:
            self.nav_deadline = 0.0
            self.nav_velocity = ZERO
        if not self.healthy or self.estopped:
            return ZERO
        if self.lease:
            return self.velocity
        if self.nav_allowed and self.nav_deadline > now:
            return self.nav_velocity
        return ZERO

    def command(self, action, *, lease=None, challenge=None, deadman=False,
                linear=0.0, angular=0.0):
        self.output()
        now = self.clock()
        if action == "estop":
            self.estopped = True
            self.revoke()
        elif action == "cancel_nav":
            self.nav_deadline = 0.0
            self.nav_velocity = ZERO
            return {"estopped": self.estopped, "nav_cancelled": True}
        elif action == "reset":
            if not self.healthy:
                raise ValueError("反馈异常，无法复位")
            self.revoke()
            self.estopped = False
        elif action == "acquire":
            if not self.motion_allowed or not self.healthy or self.estopped or self.lease:
                raise ValueError("遥控未放行、反馈异常、急停锁存或租约已占用")
            self.lease = secrets.token_urlsafe(24)
            self.challenge = secrets.token_urlsafe(24)
            self.deadline = now + COMMAND_TIMEOUT
            return {"lease": self.lease, "challenge": self.challenge}
        elif action in {"drive", "release"}:
            if not lease or lease != self.lease:
                raise ValueError("遥控租约无效")
            if action == "release" or not deadman:
                self.lease = self.challenge = None
                self.deadline = 0.0
                self.velocity = ZERO
            else:
                if challenge != self.challenge:
                    raise ValueError("遥控指令重复或已过期")
                if not all(math.isfinite(value) for value in (linear, angular)):
                    self.revoke()
                    raise ValueError("速度需要有限数值")
                self.velocity = (
                    max(-self.max_linear, min(self.max_linear, linear)),
                    max(-self.max_angular, min(self.max_angular, angular)),
                )
                self.deadline = now + COMMAND_TIMEOUT
                self.challenge = secrets.token_urlsafe(24)
                return {"challenge": self.challenge}
        else:
            raise ValueError("未知安全操作")
        return {"estopped": self.estopped}
