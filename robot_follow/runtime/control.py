"""Shared run controls; callers protect follow state with the runtime lock."""
from dataclasses import dataclass, field
from threading import Event


@dataclass
class RunControl:
    following: bool = False
    gesture_start_allowed: bool = True
    servo_failed: bool = False
    quit_requested: Event = field(default_factory=Event)
    returning_home: bool = False
    cancel_home: Event = field(default_factory=Event)
    boundary_arrived_at: float | None = None
    hand_conflict: bool = False

    def start_following(self, enabled, *, gesture=False):
        if enabled and not (self.hand_conflict or self.servo_failed or self.returning_home):
            if not gesture or self.gesture_start_allowed:
                self.following = True
                self.gesture_start_allowed = False

    def update_hand_conflict(self, reason, *, single_hand_ready):
        if reason:
            self.hand_conflict = True
            if self.following:
                self.following = False
                self.gesture_start_allowed = False
        elif single_hand_ready:
            self.hand_conflict = False
