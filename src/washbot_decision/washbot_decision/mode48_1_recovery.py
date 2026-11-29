"""Mode48.1 recovery evidence; independent of ROS and never authorizes a Twist."""
class RecoveryGate:
    def __init__(self, reason, now, previous_state, odom=3, scan=2, safety=3):
        self.reason, self.since, self.previous_state = reason, now, previous_state
        self.required = {'odom': odom, 'scan': scan, 'safety': safety, 'collision': safety}
        self.counts = dict.fromkeys(self.required, 0)
        self.stamps = dict.fromkeys(self.required, 0)
        self.manual = reason == 'emergency_stop'
        self.collision = reason == 'collision'
        self.ultrasonic = reason == 'ultrasonic_hard_stop'
        self.manual_confirmed = False

    def fail(self, reason):
        self.reason = reason
        self.manual |= reason == 'emergency_stop'
        self.collision |= reason == 'collision'
        self.ultrasonic |= reason == 'ultrasonic_hard_stop'
        self.manual_confirmed = False
        for name in self.counts:
            self.counts[name] = 0

    def record(self, name, stamp, good=True):
        if stamp <= self.stamps[name]:
            return
        self.stamps[name] = stamp
        self.counts[name] = min(self.required[name], self.counts[name]+1) if good else 0

    @property
    def stable(self):
        return (all(self.counts[k] >= self.required[k] for k in ('odom', 'scan', 'safety'))
                and ('link' not in self.required or self.counts['link'] >= self.required['link'])
                and (not self.collision or self.counts['collision'] >= self.required['collision']))

    def status(self):
        return dict(pause_reason=self.reason, pause_since=self.since, previous_state=self.previous_state,
                    resume_policy='MANUAL_RESUME' if self.manual else 'AUTO_RESUME',
                    recovery_odom_count=self.counts['odom'], recovery_scan_count=self.counts['scan'],
                    recovery_safety_clear_count=self.counts['safety'],
                    recovery_collision_clear_count=self.counts['collision'],
                    recovery_required=dict(self.required))
