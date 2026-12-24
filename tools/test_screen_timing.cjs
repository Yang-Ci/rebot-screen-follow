const test = require('node:test');
const assert = require('node:assert/strict');
const FaceTiming = require('../web/screen-timing.js');

test('continuous 5 fps detection with 180 ms inference keeps the target', () => {
  const timing = new FaceTiming();
  for (let frame = 0; frame < 10; frame++) {
    const captured = frame * 200;
    const received = captured + 180;
    if (frame) assert.equal(timing.expired(received), false);
    assert.equal(timing.update(captured, received, true), true);
    assert.equal(timing.delayed, false);
  }
  assert.equal(timing.expired(timing.replyAt + 401), true);
});

test('explicit misses retain the original 150 ms deadline even after slow inference', () => {
  const timing = new FaceTiming();
  timing.update(0, 200, true);
  assert.equal(timing.update(205, 250, false), false);
  assert.equal(timing.update(260, 330, false), false);
  assert.equal(timing.expired(350), false);
  assert.equal(timing.expired(351), true);
});

test('brief miss followed by a new observation restores the normal deadline', () => {
  const timing = new FaceTiming();
  timing.update(0, 20, true);
  timing.update(32, 52, false);
  assert.equal(timing.expired(84), false);
  assert.equal(timing.update(64, 84, true), true);
  assert.equal(timing.expired(234), false);
  assert.equal(timing.expired(235), true);
});

test('stale boxes do not renew tracking and the next fresh face can recover', () => {
  const timing = new FaceTiming();
  timing.update(0, 30, true);
  assert.equal(timing.update(50, 470, true), false);
  assert.equal(timing.delayed, true);
  assert.equal(timing.expired(470), true);
  assert.equal(timing.update(480, 500, true), true);
  assert.equal(timing.delayed, false);
  assert.equal(timing.expired(500), false);
});
