"""Checks of the go message filter (my_examples/go_signal.py)."""
from my_examples.go_signal import GoFilter, make_go


def test_new_go_accepted_once():
    f = GoFilter(max_age=3.0, start_time=100.0)
    text = make_go(stamp=105.0, go_id='a')
    assert f.check(text, now=105.1)[0]
    assert f.check(text, now=105.2) == (False, 'repeated')   # the sender repeats it
    assert f.check(make_go(stamp=106.0, go_id='b'), now=106.1)[0]


def test_old_go_ignored():
    f = GoFilter(max_age=3.0, start_time=100.0)
    assert not f.check(make_go(stamp=101.0, go_id='a'), now=105.0)[0]


def test_go_from_before_start_ignored():
    """FleetMQ delivers the last go again to a receiver started later."""
    f = GoFilter(max_age=3.0, start_time=100.0)
    ok, reason = f.check(make_go(stamp=96.0, go_id='a'), now=96.5)
    assert not ok and 'before' in reason


def test_bad_message():
    f = GoFilter()
    assert not f.check('{"x": 1}')[0]
    assert not f.check('garbage')[0]
