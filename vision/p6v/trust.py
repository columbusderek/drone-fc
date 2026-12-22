"""Says when the camera + IMU estimate (vio.py) should not be believed (plan Step 8, 5d).

update() takes the warning signs of one picture (StereoVIO.sign) and returns a level:
  start   gravity and speed not found yet
  good    use it
  coast   the view was lost for a moment: carried by the IMU, still usable, the error grows
  bad     do not use it
Bad has four causes, because no single sign sees them all (made-up trouble on EuRoC flights, 2026-12-20):
  fooled  camera and IMU disagree between two keyframes (something moving fills the view)
  jump    the pose jumps against the IMU's step from one picture to the next (hardly any view, a wrong reacquire)
  blind   lost for too long; time without a view counts up, time with one counts down, so flicker does not clear it
  crowded pictures keep getting lost while most points are left out as movers: too little of the still scene is seen
Bad lasts until everything has been quiet for `quiet_s`. Coordinates may have jumped meanwhile: a user of the pose must
take its position afresh after bad.
"""
from dataclasses import dataclass


@dataclass
class TrustSettings:
    link_bad: float = 25.0               # IMU misfit per number at a new keyframe (about 1 when all is well)
    link_ok: float = 12.0                # ... below which it counts as quiet again
    step_bad_mm: float = 150.0           # jump against the IMU's step in one picture
    step_ok_mm: float = 100.0
    blind_bad_s: float = 1.2
    blind_cap_s: float = 2.5
    quiet_s: float = 1.0
    crowd_share: float = .5              # a lost picture counts as crowded when more than this share were movers
    crowd_tau_s: float = 1.0             # share of crowded pictures, averaged over about this long ...
    crowd_bad: float = .15               # ... above which it is bad
    drift: float = .08                   # m/s of speed error per second blind (seen: up to about that)


class Trust:
    def __init__(self, settings=None):
        self.s = settings or TrustSettings()
        self.level, self.why, self.blind, self.quiet = 'start', '', 0.0, 0.0
        self.speed_sd = float('inf')     # m/s, rough: for the receiver's filter
        self.sd_v = .02
        self.crowd = 0.0

    def update(self, q):
        s = self.s
        if not q['started']:
            self.level, self.why, self.blind, self.quiet, self.speed_sd = 'start', '', 0.0, 0.0, float('inf')
            return self.level
        dt = q['dt']
        self.blind = max(0.0, self.blind - dt) if q['ok'] else min(s.blind_cap_s, self.blind + dt)
        self.sd_v = q.get('sd_v', self.sd_v)
        full = not q['ok'] and q.get('gated', 0) > s.crowd_share * max(1, q.get('had', 0))
        self.crowd += (full - self.crowd) * min(1.0, dt / s.crowd_tau_s)
        link, step = q.get('link_new', 0.0), q.get('step_mm', 0.0)
        why = 'fooled' if link > s.link_bad else 'jump' if step > s.step_bad_mm else 'blind' if self.blind > s.blind_bad_s else \
            'crowded' if self.crowd > s.crowd_bad else ''
        self.quiet = self.quiet + dt if q['ok'] and link < s.link_ok and step < s.step_ok_mm else 0.0
        if why:
            self.level, self.why, self.quiet = 'bad', why, 0.0
        elif self.level != 'bad' or self.quiet >= s.quiet_s:
            self.level, self.why = ('coast' if self.blind > 0 else 'good'), ''
        self.speed_sd = 5.0 if self.level == 'bad' else ((3 * self.sd_v) ** 2 + (s.drift * self.blind) ** 2) ** .5
        return self.level
