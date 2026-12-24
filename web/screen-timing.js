'use strict';

// Capture time identifies distinct observations. Arrival time measures silence
// from the detector. A slow detector can still return a face on every frame.
class FaceTiming {
  static GRACE_MS = 150;
  static MAX_DELAY_MS = 400;

  constructor() {
    this.replyAt = null;
    this.faceAt = null;
    this.deadline = 0;
    this.delayed = false;
  }

  update(captured, received, single) {
    const delay = received - captured;
    const interval = this.replyAt === null ? delay : received - this.replyAt;
    this.replyAt = received;
    this.delayed = delay > FaceTiming.MAX_DELAY_MS;
    if (!single || this.delayed) {
      // An explicit miss cannot extend the grace period.
      if (this.faceAt !== null) this.deadline = this.faceAt + FaceTiming.GRACE_MS;
      return false;
    }
    this.faceAt = received;
    // Allow one normal processing interval plus jitter while awaiting a reply.
    const wait = Math.max(FaceTiming.GRACE_MS, 1.5 * Math.max(interval, delay));
    this.deadline = received + Math.min(wait, FaceTiming.MAX_DELAY_MS);
    return true;
  }

  expired(now) {
    return now > this.deadline;
  }
}
if (typeof module !== 'undefined') module.exports = FaceTiming;
