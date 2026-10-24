import pytest
import yaml

from imdl_autonomy.silo_tracking import (
    DispenseTracker,
    SiloSpec,
    specs_from_config,
)


def _specs():
    return [
        SiloSpec('S1', 'Silo 1', 'silage', 0.0, 1.0,
                 capacity_kg=200.0, start_kg=100.0, target_kg=6.0),
        SiloSpec('S2', 'Silo 2', 'maize', 1.0, 1.0,
                 capacity_kg=200.0, start_kg=50.0, target_kg=4.0),
        SiloSpec('S3', 'Silo 3', 'mineral', 2.0, 1.0,
                 capacity_kg=50.0, start_kg=40.0, target_kg=0.0),
    ]


def _tracker():
    return DispenseTracker(_specs(), batch_name='Test ration')


def _by_id(snapshot, silo_id):
    return next(s for s in snapshot['silos'] if s['id'] == silo_id)


# ---------------------------------------------------------------- attribution


def test_weight_gained_with_one_gate_open_is_credited_to_that_silo():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(2.5, 1.0)

    assert t.silos['S1'].dispensed_kg == pytest.approx(2.5)
    assert t.silos['S2'].dispensed_kg == pytest.approx(0.0)


def test_closing_a_gate_freezes_what_it_delivered():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(6.0, 1.0)
    t.command_gate('S1', 0.0, 1.0)

    # Whatever else goes into the mixer afterwards is not S1's.
    t.command_gate('S2', 50.0, 2.0)
    t.update_weight(10.0, 3.0)

    assert t.silos['S1'].dispensed_kg == pytest.approx(6.0)
    assert t.silos['S2'].dispensed_kg == pytest.approx(4.0)


def test_a_second_leg_from_the_same_silo_adds_to_its_total():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 60.0, 0.0)
    t.update_weight(2.0, 1.0)
    t.command_gate('S1', 0.0, 1.0)
    t.command_gate('S1', 60.0, 5.0)
    t.update_weight(3.5, 6.0)

    assert t.silos['S1'].dispensed_kg == pytest.approx(3.5)


def test_gain_with_no_gate_open_is_reported_but_not_credited():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.update_weight(1.2, 1.0)

    snapshot = t.snapshot(1.0)
    assert all(s['dispensed_kg'] == 0.0 for s in snapshot['silos'])
    assert snapshot['provenance']['unattributed_kg'] == pytest.approx(1.2)


def test_two_open_gates_split_by_opening_and_are_flagged_as_ambiguous():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 75.0, 0.0)
    t.command_gate('S2', 25.0, 0.0)
    t.update_weight(4.0, 1.0)

    assert t.silos['S1'].dispensed_kg == pytest.approx(3.0)
    assert t.silos['S2'].dispensed_kg == pytest.approx(1.0)
    assert t.snapshot(1.0)['provenance']['ambiguous_attribution'] is True


def test_one_open_gate_is_not_flagged_as_ambiguous():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 75.0, 0.0)
    t.update_weight(1.0, 1.0)

    assert t.snapshot(1.0)['provenance']['ambiguous_attribution'] is False


# --------------------------------------------------------------- robustness


def test_load_cell_noise_does_not_accumulate_while_a_gate_sits_open():
    # The reason attribution is anchored rather than integrated: a scale that
    # jitters either side of a steady weight must not invent feed.
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 40.0, 0.0)
    t.update_weight(3.0, 1.0)
    for i, jitter in enumerate([0.03, -0.04, 0.05, -0.03, 0.04, -0.05] * 20):
        t.update_weight(3.0 + jitter, 2.0 + i * 0.1)

    assert t.silos['S1'].dispensed_kg == pytest.approx(3.0, abs=0.06)


def test_a_tare_mid_batch_does_not_take_feed_back_off_a_silo():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(5.0, 1.0)
    t.update_weight(0.0, 2.0)           # somebody tared, or the mixer emptied

    assert t.silos['S1'].dispensed_kg == pytest.approx(5.0)

    t.update_weight(1.5, 3.0)           # dispensing continues from the new zero
    assert t.silos['S1'].dispensed_kg == pytest.approx(6.5)


def test_an_unknown_silo_id_is_rejected_rather_than_created():
    t = _tracker()
    assert t.command_gate('S9', 50.0, 0.0) is False
    assert 'S9' not in t.silos


def test_close_all_gates_keeps_the_totals():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(2.0, 1.0)
    t.close_all_gates(1.0)

    assert t.silos['S1'].dispensed_kg == pytest.approx(2.0)
    assert all(not s.is_open for s in t.silos.values())


def test_reset_batch_clears_totals_but_not_levels():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(6.0, 1.0)
    level_before = t.silos['S1'].fill_pct
    t.reset_batch(1.0, batch_name='Evening ration')

    assert t.silos['S1'].dispensed_kg == pytest.approx(0.0)
    # The 6 kg left the silo; a new batch does not put it back.
    assert t.silos['S1'].fill_pct == pytest.approx(level_before)
    assert t.batch_name == 'Evening ration'


def test_refill_restores_the_level_without_erasing_the_batch():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(6.0, 1.0)
    assert t.silos['S1'].fill_pct == pytest.approx(47.0)

    assert t.refill('S1', 1.0) is True

    # Back to the configured 100 of 200 kg, but the batch still knows that
    # 6 kg of this ration came from S1.
    assert t.silos['S1'].fill_pct == pytest.approx(50.0)
    assert t.silos['S1'].dispensed_kg == pytest.approx(6.0)


def test_refilling_mid_leg_does_not_lose_the_feed_still_flowing():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(2.0, 1.0)
    t.refill('S1', 1.0)
    t.update_weight(5.0, 2.0)

    assert t.silos['S1'].dispensed_kg == pytest.approx(5.0)
    # Only the 3 kg since the refill counts against the new level.
    assert t.silos['S1'].drawn_kg == pytest.approx(3.0)


def test_refill_of_an_unknown_silo_is_rejected():
    assert _tracker().refill('S9', 0.0) is False


def test_a_tare_does_not_move_the_level():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(5.0, 1.0)
    level = t.silos['S1'].fill_pct
    t.update_weight(0.0, 2.0)

    assert t.silos['S1'].fill_pct == pytest.approx(level)


# ----------------------------------------------------------------- reporting


def test_level_is_the_start_level_minus_what_came_out():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(10.0, 1.0)

    # 100 kg start, 200 kg capacity, 10 kg out -> 90 of 200.
    assert _by_id(t.snapshot(1.0), 'S1')['fill_pct'] == pytest.approx(45.0)


def test_flow_follows_the_weight_slope_and_falls_to_zero_when_it_stops():
    t = _tracker()
    t.command_gate('S1', 70.0, 0.0)
    for i in range(16):                 # 0.4 kg/s for 1.5 s
        step = i * 0.1
        t.update_weight(step * 0.4, step)

    assert t.flow_kgps(1.5) == pytest.approx(0.4, abs=0.02)

    for i in range(16):                 # then nothing moves
        step = 1.5 + i * 0.1
        t.update_weight(0.6, step)
    assert t.flow_kgps(3.0) == pytest.approx(0.0, abs=1e-6)


def test_flow_is_split_between_open_gates_in_the_snapshot():
    t = _tracker()
    t.command_gate('S1', 75.0, 0.0)
    t.command_gate('S2', 25.0, 0.0)
    for i in range(16):
        step = i * 0.1
        t.update_weight(step * 0.4, step)

    snapshot = t.snapshot(1.5)
    assert _by_id(snapshot, 'S1')['flow_kgps'] == pytest.approx(0.3, abs=0.02)
    assert _by_id(snapshot, 'S2')['flow_kgps'] == pytest.approx(0.1, abs=0.02)


def test_a_silent_load_cell_reads_as_stale_with_no_flow():
    t = _tracker()
    t.command_gate('S1', 70.0, 0.0)
    for i in range(16):
        step = i * 0.1
        t.update_weight(step * 0.4, step)

    snapshot = t.snapshot(30.0)
    assert snapshot['provenance']['weight_stale'] is True
    assert _by_id(snapshot, 'S1')['flow_kgps'] == 0.0


def test_states_say_what_an_operator_should_look_at_first():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    assert _by_id(t.snapshot(0.0), 'S1')['state'] == 'queued'
    # S3 owes the ration nothing.
    assert _by_id(t.snapshot(0.0), 'S3')['state'] == 'idle'

    t.command_gate('S1', 70.0, 0.0)
    assert _by_id(t.snapshot(0.0), 'S1')['state'] == 'dispensing'

    t.update_weight(6.0, 1.0)
    t.command_gate('S1', 0.0, 1.0)
    assert _by_id(t.snapshot(1.0), 'S1')['state'] == 'done'

    t.set_fault('S2', True)
    assert _by_id(t.snapshot(1.0), 'S2')['state'] == 'fault'


def test_a_nearly_empty_silo_reads_as_low():
    t = DispenseTracker([
        SiloSpec('S1', 'Silo 1', 'mineral', 0.0, 0.0,
                 capacity_kg=50.0, start_kg=2.0, target_kg=0.5),
    ])
    assert _by_id(t.snapshot(0.0), 'S1')['state'] == 'low'


def test_snapshot_says_which_numbers_are_measured():
    t = _tracker()
    provenance = t.snapshot(0.0)['provenance']

    assert provenance['gate_open_pct'] == 'commanded'
    assert provenance['dispensed_kg'] == 'load cell'
    assert 'estimated' in provenance['fill_pct']


def test_batch_progress_is_dispensed_over_the_sum_of_targets():
    t = _tracker()
    t.update_weight(0.0, 0.0)
    t.command_gate('S1', 70.0, 0.0)
    t.update_weight(5.0, 1.0)

    batch = t.snapshot(1.0)['batch']
    assert batch['target_kg'] == pytest.approx(10.0)      # 6.0 + 4.0 + 0.0
    assert batch['progress_pct'] == pytest.approx(50.0)
    assert batch['name'] == 'Test ration'


def test_active_silo_is_the_open_one():
    t = _tracker()
    assert t.snapshot(0.0)['active'] is None
    t.command_gate('S2', 30.0, 0.0)
    assert t.snapshot(0.0)['active'] == 'S2'


# --------------------------------------------------------------------- config


def test_config_round_trips_the_shipped_silos_yaml():
    from pathlib import Path
    path = Path(__file__).parents[1] / 'config' / 'silos.yaml'
    specs, batch_name = specs_from_config(yaml.safe_load(path.read_text()))

    assert batch_name
    assert len(specs) >= 1
    assert len({s.silo_id for s in specs}) == len(specs)
    for spec in specs:
        assert spec.capacity_kg > 0.0
        assert 0.0 <= spec.start_kg <= spec.capacity_kg


@pytest.mark.parametrize('config, message', [
    ({'silos': []}, 'no silos'),
    ({'silos': [{'name': 'x', 'capacity_kg': 1.0}]}, 'no id'),
    ({'silos': [{'id': 'A', 'capacity_kg': 0.0}]}, 'capacity_kg'),
    ({'silos': [{'id': 'A', 'capacity_kg': 10.0, 'start_kg': 11.0}]}, 'exceeds capacity'),
    ({'silos': [{'id': 'A', 'capacity_kg': 1.0},
                {'id': 'A', 'capacity_kg': 1.0}]}, 'duplicate'),
])
def test_bad_config_is_rejected_rather_than_defaulted(config, message):
    with pytest.raises(ValueError, match=message):
        specs_from_config(config)
