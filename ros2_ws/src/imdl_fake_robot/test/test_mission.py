"""The fake batch: the weight moves, and everything else is read off it."""

import json

import pytest

from imdl_fake_robot.arena import feed_arena
from imdl_fake_robot.mission import MIX_SECONDS, build_mission

SILOS = [
    {'id': 'S1', 'name': 'Silo 1', 'feed': 'silage', 'x': -0.60, 'y': 1.05,
     'capacity_kg': 240.0, 'start_kg': 206.0, 'target_kg': 6.0},
    {'id': 'S2', 'name': 'Silo 2', 'feed': 'maize', 'x': 0.25, 'y': 1.05,
     'capacity_kg': 240.0, 'start_kg': 187.0, 'target_kg': 4.0},
    {'id': 'S3', 'name': 'Silo 3', 'feed': 'concentrate', 'x': 1.10,
     'y': 1.05, 'capacity_kg': 120.0, 'start_kg': 55.0, 'target_kg': 1.5},
    {'id': 'S4', 'name': 'Silo 4', 'feed': 'mineral', 'x': 1.95, 'y': 1.05,
     'capacity_kg': 60.0, 'start_kg': 5.4, 'target_kg': 0.3},
]

VALVES = [
    {'name': 'valve1', 'channel': 13, 'open': 140.0, 'closed': 285.0},
    {'name': 'valve2', 'channel': 14, 'open': 110.0, 'closed': -60.0},
    {'name': 'valve3', 'channel': 15, 'open': 55.0, 'closed': 230.0},
]

DT = 0.05


def make():
    silos = [dict(s) for s in SILOS]
    return build_mission(silos, VALVES, 'Test ration', feed_arena(silos))


def run_for(mission, seconds, stop_at=None):
    for _ in range(int(seconds / DT)):
        mission.step(DT)
        if stop_at and mission.state == stop_at:
            return True
    return False


@pytest.fixture
def mission():
    return make()


def test_three_silos_get_a_valve_and_the_fourth_gets_the_door(mission):
    """Three PCA9685 channels exist. Inventing a valve4 would cost somebody
    an afternoon looking for it on the Pi."""
    kinds = [mission.outlets[s['id']].kind for s in SILOS]
    assert kinds == ['valve', 'valve', 'valve', 'door']


def test_nothing_is_open_before_the_run_starts(mission):
    assert mission.open_outlets == []
    assert mission.mixer_kg == 0.0


def test_a_whole_batch_delivers_every_target(mission):
    assert run_for(mission, 400, stop_at='DONE'), mission.state
    for spec in SILOS:
        silo = mission.silo(spec['id'])
        assert silo.dispensed_kg == pytest.approx(spec['target_kg'], abs=0.05)
    assert mission.mixer_kg == pytest.approx(mission.target_kg, abs=0.1)


def test_dispensed_weight_is_read_off_the_scale_not_off_the_command(mission):
    """The fake has to exercise the real attribution rather than agree with
    it by construction, so the only thing a gate does is let weight in."""
    run_for(mission, 60, stop_at='DISPENSING')
    before = mission.mixer_kg
    run_for(mission, 2.0)
    silo = mission.silo(mission.active)
    assert silo.dispensed_kg == pytest.approx(mission.mixer_kg - before,
                                              abs=1e-6)


def test_a_silo_level_falls_by_what_came_out_of_it(mission):
    run_for(mission, 400, stop_at='DONE')
    silo = mission.silo('S1')
    assert silo.drawn_since_refill_kg == pytest.approx(6.0, abs=0.05)
    expected = 100.0 * (206.0 - silo.drawn_since_refill_kg) / 240.0
    assert silo.fill_pct == pytest.approx(expected, abs=0.1)


def test_the_smallest_silo_reads_low_once_the_batch_has_run(mission):
    """S4 starts at 5.4 kg of 60, which is 9 percent: a level alert, and the
    page has to be given one to render."""
    run_for(mission, 400, stop_at='DONE')
    entry = next(s for s in mission.silo_status()['silos'] if s['id'] == 'S4')
    assert entry['state'] == 'low'


def test_the_mixer_runs_only_after_the_ration_is_loaded(mission):
    assert run_for(mission, 400, stop_at='MIXING')
    assert mission.motors == [0.0, 0.0], 'not until MIXING has run a tick'
    mission.step(DT)
    assert mission.motors == pytest.approx([0.65, -0.65])
    run_for(mission, MIX_SECONDS + 1)
    assert mission.state == 'DONE'
    assert mission.motors == [0.0, 0.0]


def test_a_batch_restarts_so_a_page_left_open_keeps_moving(mission):
    run_for(mission, 400, stop_at='DONE')
    assert run_for(mission, 30, stop_at='NAVIGATING')
    assert mission.silo('S1').dispensed_kg == pytest.approx(0.0, abs=0.01)
    # A new ration does not refill anything: the levels carry over.
    assert mission.silo('S1').drawn_since_refill_kg > 5.0


def test_the_robot_stays_out_of_the_solids(mission):
    for _ in range(int(200 / DT)):
        mission.step(DT)
        assert not mission.arena.occupied(mission.x, mission.y)


def test_the_valve_angle_is_the_calibrated_one(mission):
    """valve1 closes at 285 and opens at 140 -- backwards, as measured. An
    angle that assumed closed < open would drive it the wrong way."""
    outlet = mission.outlets['S1']
    outlet.set_open_pct(0.0)
    assert outlet.valve.angle == pytest.approx(285.0)
    outlet.set_open_pct(100.0)
    assert outlet.valve.angle == pytest.approx(140.0)
    outlet.set_open_pct(50.0)
    assert outlet.valve.angle == pytest.approx(212.5)


def test_an_opening_is_capped_at_the_ends(mission):
    outlet = mission.outlets['S2']
    outlet.set_open_pct(300.0)
    assert outlet.open_pct == 100.0
    outlet.set_open_pct(-20.0)
    assert outlet.open_pct == 0.0


def test_the_door_is_commanded_in_a_fraction_not_a_percentage(mission):
    outlet = mission.outlets['S4']
    outlet.set_open_pct(50.0)
    assert outlet.door_position == pytest.approx(0.5)


def test_a_zero_twist_stops_everything(mission):
    run_for(mission, 60, stop_at='DISPENSING')
    mission.command_velocity(0.0, 0.0)
    assert mission.v == 0.0
    assert mission.open_outlets == []
    assert mission.active is None
    assert mission.state == 'IDLE'


def test_a_zero_twist_does_not_need_a_restart(mission):
    """An E-stop that wedges the demo is worse than no E-stop."""
    run_for(mission, 60, stop_at='DISPENSING')
    mission.command_velocity(0.0, 0.0)
    assert run_for(mission, 60, stop_at='DISPENSING')


def test_driving_by_hand_moves_the_robot_and_the_run_waits(mission):
    run_for(mission, 1.0)
    before = (mission.x, mission.y)
    state = mission.state
    mission.command_velocity(0.2, 0.0)
    run_for(mission, 0.5)
    assert (mission.x, mission.y) != before
    assert mission.state == state


def test_weight_gained_with_nothing_open_is_reported_not_credited(mission):
    """One scale cannot tell feed from somebody leaning on the mixer, so the
    honest thing is to say so."""
    mission.outlets['S1'].set_open_pct(60.0)
    mission.step(DT)
    assert mission.unattributed_kg > 0
    assert mission.silo('S1').dispensed_kg == 0.0


def test_two_open_gates_are_flagged_as_ambiguous(mission):
    mission.operator_gate('S1', 70.0)
    mission.outlets['S2'].set_open_pct(70.0)
    mission.step(DT)
    assert mission.silo_status()['provenance']['ambiguous_attribution']


def test_an_operator_gate_takes_the_batch_over(mission):
    run_for(mission, 60, stop_at='DISPENSING')
    mission.operator_gate('S3', 40.0)
    assert mission.active == 'S3'
    assert mission.state == 'DISPENSING'
    assert mission.outlets['S3'].open_pct == 40.0


def test_closing_a_gate_by_hand_releases_the_anchor(mission):
    mission.operator_gate('S2', 50.0)
    mission.operator_gate('S2', 0.0)
    assert mission.active is None
    assert mission.state == 'IDLE'


def test_close_all_keeps_the_totals(mission):
    run_for(mission, 60, stop_at='DISPENSING')
    run_for(mission, 5.0)
    delivered = mission.silo('S1').dispensed_kg
    assert delivered > 0
    mission.close_all()
    assert mission.open_outlets == []
    assert mission.silo('S1').dispensed_kg == delivered


def test_a_refill_resets_the_level_and_not_the_delivery(mission):
    run_for(mission, 60, stop_at='DISPENSING')
    run_for(mission, 5.0)
    delivered = mission.silo('S1').dispensed_kg
    mission.refill('S1')
    assert mission.silo('S1').fill_pct == pytest.approx(206.0 / 2.40, abs=0.1)
    assert mission.silo('S1').dispensed_kg == delivered


def test_a_faulted_silo_is_shut_and_skipped(mission):
    mission.set_fault('S2', True)
    assert 'S2' not in mission.queue
    assert mission.outlets['S2'].open_pct == 0.0
    assert run_for(mission, 400, stop_at='DONE')
    assert mission.silo('S2').dispensed_kg == 0.0
    entry = next(s for s in mission.silo_status()['silos'] if s['id'] == 'S2')
    assert entry['state'] == 'fault'


def test_a_silo_cannot_deliver_more_than_it_holds(mission):
    silo = mission.silo('S4')
    silo.start_kg = 0.1
    silo.target_kg = 5.0
    mission.operator_gate('S4', 100.0)
    run_for(mission, 30)
    assert silo.dispensed_kg == pytest.approx(0.1, abs=1e-6)


def test_the_weight_reading_is_noisy_but_never_negative(mission):
    readings = [mission.weight_reading() for _ in range(200)]
    assert len(set(readings)) > 100, 'a constant reading is not a load cell'
    assert all(r >= 0.0 for r in readings)


def test_the_four_cells_sum_to_the_total(mission):
    run_for(mission, 60, stop_at='DISPENSING')
    run_for(mission, 4.0)
    cells = mission.cell_readings()
    assert len(cells) == 4
    assert sum(cells) == pytest.approx(mission.mixer_kg, abs=0.1)


def test_the_status_payload_says_it_is_simulated(mission):
    """The one thing this must never do is look like a real run."""
    payload = json.loads(json.dumps(mission.silo_status()))
    assert 'imdl_fake_robot' in payload['provenance']['source']


def test_the_status_payload_has_the_documented_fields(mission):
    run_for(mission, 60, stop_at='DISPENSING')
    payload = mission.silo_status()
    assert set(payload) >= {'active', 'batch', 'silos', 'provenance'}
    assert set(payload['provenance']) >= {
        'gate_open_pct', 'fill_pct', 'dispensed_kg', 'weight_stale',
        'ambiguous_attribution', 'unattributed_kg'}
    for entry in payload['silos']:
        assert set(entry) >= {
            'id', 'name', 'feed', 'x', 'y', 'fill_pct', 'capacity_kg',
            'gate_open_pct', 'flow_kgps', 'dispensed_kg', 'target_kg',
            'state', 'drawn_since_refill_kg', 'temp_c'}


def test_the_gate_opening_in_the_payload_is_the_commanded_one(mission):
    mission.operator_gate('S1', 37.0)
    entry = next(s for s in mission.silo_status()['silos'] if s['id'] == 'S1')
    assert entry['gate_open_pct'] == pytest.approx(37.0)


def test_flow_is_only_reported_for_the_silo_being_credited(mission):
    run_for(mission, 60, stop_at='DISPENSING')
    run_for(mission, 2.0)
    flowing = [s['id'] for s in mission.silo_status()['silos']
               if s['flow_kgps'] > 0]
    assert flowing == [mission.active]


def test_the_wheel_ticks_only_move_while_the_robot_does(mission):
    run_for(mission, 400, stop_at='DISPENSING')
    ticks = mission.left_ticks
    run_for(mission, 3.0)
    assert mission.left_ticks == ticks


def test_the_battery_drains_faster_while_driving():
    driving, parked = make(), make()
    run_for(driving, 20)
    for _ in range(int(20 / DT)):
        # Somebody holding the E-stop down: the run never gets the wheels.
        parked.command_velocity(0.0, 0.0)
        parked.step(DT)
    assert parked.v == 0.0
    assert driving.battery_pct < parked.battery_pct


def test_the_same_seed_is_the_same_run():
    """A fake nobody can reproduce is a fake nobody can file a bug against."""
    first, second = make(), make()
    run_for(first, 30)
    run_for(second, 30)
    assert (first.x, first.y, first.mixer_kg) == (
        second.x, second.y, second.mixer_kg)
    assert first.weight_reading() == second.weight_reading()
