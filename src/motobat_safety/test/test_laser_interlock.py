"""The laser-enable interlock of S4b and S1b, checked exhaustively. (task 3.5b; S1b 1 Jan 2027)"""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import laser_interlock as LI  # noqa: E402


@pytest.fixture(scope='module', params=['s4b', 's1b'])
def found(request):
    return LI.CELLS[request.param], LI.check(LI.CELLS[request.param])


def test_fault_free_never_enables_unsafely_and_never_gets_stuck_off(found):
    _, r = found
    assert r['free'].bad is None
    assert r['free'].stuck == 0


def test_every_single_stuck_channel_is_survived_and_detected(found):
    cell, r = found
    assert len(r['faults']) == 4 * len(cell.inputs)
    for f, x in r['faults'].items():
        assert x.bad is None, (f, x.bad)
        assert x.caught, f


def test_single_channel_design_fails_the_same_check(found):
    cell, r = found
    bad = [f for f, x in r['single'].items() if x.bad]
    assert ('lock', 0, True) in bad            # a lying lock monitor: laser on with the door unlocked
    if cell is LI.S1B:                         # and a press or a head that only says it is in place
        assert ('press', 0, True) in bad and ('plates', 0, True) in bad and ('lock2', 0, True) in bad


def test_design_without_the_restart_lockout_fails_the_same_check(found):
    _, r = found
    assert r['no_lockout'].bad[1] == ['laser on with no reset and new request since the last trip']


def test_a_lock_that_ignores_the_robot_fails_the_same_check(found):
    cell, r = found
    if cell is LI.S4B:
        assert r['no_still'].bad[1] == ['door unlocked while the robot moves']
    else:
        assert 'no_still' not in r             # no robot at S1b


def welding(cell=LI.S1B):
    il = LI.Interlock(cell)
    assert il.do('reset', 'shutters_close', 'clamp', *(('press_closes', 'plates_on') if cell is LI.S1B else ('robot_moves', 'robot_holds')), 'request_on')
    assert il.laser
    return il


@pytest.mark.parametrize('cell', [LI.S4B, LI.S1B], ids=['s4b', 's1b'])
def test_releasing_the_estop_or_pressing_reset_does_not_restart_the_laser(cell):
    il = welding(cell)
    il.do('estop_press')
    assert not il.laser
    il.do('reset')                             # with the e-stop still pressed: does nothing
    il.do('estop_release')
    assert not il.laser and il.blocked_by() == ['reset not pressed']
    il.do('reset')
    assert not il.laser                        # the old request does not count
    il.do('request_off', 'request_on')
    assert il.laser


def test_a_trip_leaves_the_press_closed_and_the_press_waits_for_the_laser():
    il = welding()
    il.do('press_open_request')
    assert il.laser and il.s.press             # asked while welding: it waits
    il.do('request_off')
    il.wait()
    assert not il.s.press
    il = welding()
    il.do('guard_breach')
    il.wait(10)
    assert not il.laser and il.s.press


def test_losing_the_press_or_a_plate_stops_the_laser_in_the_same_scan():
    for event in ('press_fails', 'plates_off'):
        il = welding()
        il.do(event)
        assert not il.laser


def test_a_door_asked_for_between_two_welds_waits_until_the_robot_stands():
    il = welding(LI.S4B)
    il.do('door_unlock_request')
    il.do('request_off', 'robot_moves')
    il.wait(10)
    assert not il.laser and il.s.lock          # the laser has long been off, but the arm is on its way
    il.do('robot_parks')
    assert not il.s.lock and not il.motion     # now it opens, and the robot may not start
    assert not il.do('robot_moves')


@pytest.mark.parametrize('event', ['estop_press', 'guard_breach'])
def test_a_trip_takes_the_robots_permission_until_a_reset(event):
    il = welding(LI.S4B)
    il.do('request_off', 'robot_moves', event)
    assert not il.motion
    il.do('estop_release', 'guard_repaired', 'robot_parks')
    assert not il.motion
    il.do('reset')
    assert il.motion and not il.laser


def test_what_cannot_happen_is_refused():
    il = welding()
    assert not il.do('door_open')              # locked
    assert not il.do('robot_holds')            # no robot at S1b
    assert il.laser


def test_beams_through_an_empty_press_hit_steel_not_a_pallet_opening():
    beams = LI.stray_beams()
    assert len(beams) == 4 and {w for w, _, _ in beams} == {'plate channel', 'end wall'}
    assert all(abs(y) > 167 for w, _, y in beams if w == 'plate channel')      # beside the slot, on the closed side
