"""Checks of the clock offset estimate (my_examples/clock_offset.py)."""
import random

from my_examples.clock_offset import ClockOffset


def feed(c, key, offset, t0=1000.0, n=100, dt=0.1, base=0.06, jitter=0.1, seed=0):
    """Messages sent every dt, delay base + jitter * U(0,1), receiver clock = sender + offset."""
    rnd = random.Random(seed)
    for k in range(n):
        sent = t0 + k * dt
        c.observe(key, sent, sent + base + jitter * rnd.random() + offset)


def test_synced_clocks_not_touched():
    c = ClockOffset()
    feed(c, 'a', 0.0)
    assert c.offset('a') == 0.0
    assert c.local_stamp('a', 5.0, 5.08) == 5.0


def test_receiver_ahead():
    """The lab case: the receiver 0.33 s ahead, 60 ms delay."""
    c = ClockOffset(latency=0.05)
    feed(c, 'svea7', 0.33)
    assert abs(c.offset('svea7') - (0.33 + 0.06 - 0.05)) < 0.01
    # age of a fresh message: ~ latency, not 0.39
    sent = 1010.0
    age = (sent + 0.39) - c.local_stamp('svea7', sent, sent + 0.39)
    assert 0.04 < age < 0.07


def test_receiver_behind():
    """Negative d (impossible as a delay) is always an offset."""
    c = ClockOffset(latency=0.05)
    feed(c, 'x', -0.9)
    assert abs(c.offset('x') - (-0.9 + 0.06 - 0.05)) < 0.01


def test_senders_independent():
    c = ClockOffset()
    feed(c, 'a', 0.5)
    feed(c, 'b', 0.0)
    assert c.offset('a') > 0.4 and c.offset('b') == 0.0
    assert set(c.offsets()) == {'a', 'b'}


def test_window_forgets_old_minimum():
    c = ClockOffset(window=2.0)
    feed(c, 'a', 0.0, n=30)                 # 3 s synced
    feed(c, 'a', 0.6, t0=1003.0, n=30)      # then the receiver clock jumps 0.6 s forwards
    assert c.offset('a') > 0.5


def test_unknown_sender():
    assert ClockOffset().offset('nobody') == 0.0
