"""Turn one load cell reading into per-silo dispensed weights.

The mixer has one scale and the silos have none. Nothing weighs what comes
out of a particular silo, so the only way to know that S1 delivered 6 kg is
to watch the mixer gain weight while S1's gate -- and only S1's gate -- is
open. That is what this module does, and the whole point of keeping it here
rather than in the node is that the attribution rules are worth testing
without a robot attached.

Three things are measured, and three are not. Measured: the mixer's weight,
hence what each silo dispensed and how fast it is flowing. Not measured: the
gate opening, which is a command nobody reads back; the level in a silo,
which is a configured start level minus what has come out since; and the feed
temperature, which comes from the config file if it is there at all. The
snapshot says which is which in its ``provenance`` block, so a display can be
honest about it instead of showing six numbers that look equally solid.

The attribution is anchored rather than integrated. A naive
``dispensed += weight - previous_weight`` accumulates load-cell noise for as
long as a gate is open, and the error never comes back; anchoring to the
weight at the moment the gate opened means the noise stays noise. The cost is
that any weight the mixer gains for other reasons -- someone leaning on it,
the robot clipping a post -- lands on whichever silo is open at the time.
That is why a weight drop re-anchors instead of being counted backwards, and
why gains with no gate open are reported separately as unattributed.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Iterable


#: A silo is considered empty-ish below this, and reported as a level alert.
LOW_LEVEL_PCT = 12.0

#: Weight changes smaller than this are load-cell noise, not feed.
SETTLE_KG = 0.02

#: A fall of more than this between two consecutive readings is the mixer
#: being tared or emptied, not feed flowing. Well above the noise floor, and
#: well below anything a real unload moves.
DROP_KG = 0.10

#: Flow is a slope over this much recent history. Shorter is twitchy on an
#: HX711 at ~10 Hz; longer lags the gate closing by enough to be confusing.
FLOW_WINDOW_SEC = 1.5

#: With no reading for this long the weight is stale and flow is reported as
#: zero rather than as the last slope, which would be a stuck needle.
WEIGHT_STALE_SEC = 2.0


@dataclass(frozen=True)
class SiloSpec:
    """A silo as configured. Nothing here is sensed."""

    silo_id: str
    name: str
    feed: str
    x: float
    y: float
    capacity_kg: float
    start_kg: float
    target_kg: float = 0.0
    temp_c: float | None = None

    @property
    def start_fill_pct(self) -> float:
        if self.capacity_kg <= 0.0:
            return 0.0
        return 100.0 * self.start_kg / self.capacity_kg


@dataclass
class SiloRuntime:
    """What has happened to one silo since the tracker started.

    Two counters, because they are reset by different events.
    ``dispensed_kg`` is this batch's share and goes back to zero when a new
    ration starts; ``drawn_kg`` is everything taken out since the silo was
    last refilled, and it is what the level estimate is built on. Deriving
    the level from the batch counter instead would walk the level back up
    every morning, which is exactly the kind of quiet lie a feed log must
    not tell.
    """

    spec: SiloSpec
    gate_open_pct: float = 0.0
    dispensed_kg: float = 0.0
    drawn_kg: float = 0.0
    fault: bool = False

    @property
    def remaining_kg(self) -> float:
        return max(0.0, self.spec.start_kg - self.drawn_kg)

    @property
    def fill_pct(self) -> float:
        if self.spec.capacity_kg <= 0.0:
            return 0.0
        return max(0.0, min(100.0, 100.0 * self.remaining_kg / self.spec.capacity_kg))

    @property
    def is_open(self) -> bool:
        return self.gate_open_pct > 0.0

    @property
    def is_done(self) -> bool:
        return self.spec.target_kg > 0.0 and self.dispensed_kg >= self.spec.target_kg

    def state(self) -> str:
        """The one word a display puts next to this silo.

        Ordered by what an operator needs to act on first. A silo that is
        both low and dispensing reads as dispensing: the level is already
        shown as a number, and the thing happening right now is the flow.
        """
        if self.fault:
            return 'fault'
        if self.is_open:
            return 'dispensing'
        if self.fill_pct < LOW_LEVEL_PCT:
            return 'low'
        if self.is_done:
            return 'done'
        if self.spec.target_kg > 0.0:
            return 'queued'
        return 'idle'


@dataclass
class _Anchor:
    """Mixer weight at the moment the current set of open gates was set."""

    weight_kg: float
    dispensed_kg: dict[str, float] = field(default_factory=dict)
    drawn_kg: dict[str, float] = field(default_factory=dict)


class DispenseTracker:
    """Per-silo dispensed weight, derived from the mixer's one load cell."""

    def __init__(
        self,
        specs: Iterable[SiloSpec],
        *,
        batch_name: str = 'Ration',
        settle_kg: float = SETTLE_KG,
        drop_kg: float = DROP_KG,
        flow_window_sec: float = FLOW_WINDOW_SEC,
        stale_after_sec: float = WEIGHT_STALE_SEC,
    ) -> None:
        self.silos: dict[str, SiloRuntime] = {
            spec.silo_id: SiloRuntime(spec=spec) for spec in specs
        }
        self.batch_name = batch_name
        self.settle_kg = float(settle_kg)
        self.drop_kg = float(drop_kg)
        self.flow_window_sec = float(flow_window_sec)
        self.stale_after_sec = float(stale_after_sec)

        self.weight_kg: float | None = None
        self.unattributed_kg = 0.0
        self.last_weight_at: float | None = None
        self._previous_kg: float | None = None

        self._anchor: _Anchor | None = None
        self._unattributed_base = 0.0
        self._history: deque[tuple[float, float]] = deque()

    # ------------------------------------------------------------- commands

    def command_gate(self, silo_id: str, open_pct: float, when: float) -> bool:
        """Record a commanded gate opening. Returns False for unknown ids.

        The weight gathered under the previous set of open gates is committed
        before the new one takes effect, so a gate that closes keeps exactly
        what it delivered and the next one starts from zero.
        """
        silo = self.silos.get(silo_id)
        if silo is None:
            return False
        open_pct = max(0.0, min(100.0, float(open_pct)))
        if open_pct == silo.gate_open_pct:
            return True
        self._settle(when)
        silo.gate_open_pct = open_pct
        self._reanchor()
        return True

    def close_all_gates(self, when: float) -> None:
        """Shut every gate, e.g. on an E-stop."""
        self._settle(when)
        for silo in self.silos.values():
            silo.gate_open_pct = 0.0
        self._reanchor()

    def refill(self, silo_id: str, when: float) -> bool:
        """Declare a silo back at its configured start level.

        There is no level sensor, so a refill is something a person asserts.
        It clears only the since-refill counter; what this batch has already
        taken out of the silo still happened.
        """
        silo = self.silos.get(silo_id)
        if silo is None:
            return False
        self._settle(when)
        silo.drawn_kg = 0.0
        self._reanchor()
        return True

    def set_fault(self, silo_id: str, fault: bool) -> bool:
        silo = self.silos.get(silo_id)
        if silo is None:
            return False
        silo.fault = bool(fault)
        return True

    def reset_batch(self, when: float, *, batch_name: str | None = None) -> None:
        """Start a new ration: gates shut, dispensed totals back to zero.

        Levels are not reset. What a silo has already given out is gone
        whether or not a new batch was started, and pretending otherwise
        would make the level estimate drift up every morning.
        """
        self.close_all_gates(when)
        for silo in self.silos.values():
            silo.dispensed_kg = 0.0     # drawn_kg deliberately survives
        self.unattributed_kg = 0.0
        if batch_name is not None:
            self.batch_name = batch_name
        self._reanchor()

    # -------------------------------------------------------------- weight

    def update_weight(self, kg: float, when: float) -> None:
        """Feed in one /loadcell/weight reading."""
        kg = float(kg)
        previous = self._previous_kg
        self.weight_kg = kg
        self.last_weight_at = when
        self._previous_kg = kg

        self._history.append((when, kg))
        cutoff = when - self.flow_window_sec
        while len(self._history) > 2 and self._history[0][0] < cutoff:
            self._history.popleft()

        if self._anchor is None:
            self._reanchor()
            return

        # The mixer getting lighter means it was tared, emptied, or the scale
        # glitched. Counting that as negative dispensing would credit feed
        # back to a silo it never went back into, so re-anchor on the new
        # baseline and keep the totals.
        #
        # Both tests are needed. A step down between consecutive readings
        # catches a tare even when it lands back on the anchor weight, which
        # is the common case: the bowl started empty, so taring returns it to
        # exactly where the anchor was and the level test alone sees nothing
        # happen. The level test catches a slow drain, where no single step
        # is large enough to look like anything but noise.
        stepped_down = previous is not None and kg < previous - self.drop_kg
        below_anchor = kg < self._anchor.weight_kg - self.settle_kg
        if stepped_down or below_anchor:
            self._reanchor()
            return

        self._apply(max(0.0, kg - self._anchor.weight_kg))

    def _apply(self, gain_kg: float) -> None:
        """Spread one gain over whatever gates are open."""
        assert self._anchor is not None
        if gain_kg < self.settle_kg:
            gain_kg = 0.0

        open_silos = [s for s in self.silos.values() if s.is_open]
        if not open_silos:
            self.unattributed_kg = self._unattributed_base + gain_kg
            return

        # More than one gate open means the scale cannot tell the feeds
        # apart. Splitting by commanded opening is the least bad guess, and
        # the snapshot flags it so nobody reads the split as a measurement.
        total_open = sum(s.gate_open_pct for s in open_silos)
        for silo in open_silos:
            share = (silo.gate_open_pct / total_open) if total_open > 0 else 0.0
            credited = gain_kg * share
            silo_id = silo.spec.silo_id
            silo.dispensed_kg = self._anchor.dispensed_kg.get(silo_id, 0.0) + credited
            silo.drawn_kg = self._anchor.drawn_kg.get(silo_id, 0.0) + credited

    def _settle(self, when: float) -> None:
        """Commit the gain under the current gates before they change."""
        if self._anchor is None or self.weight_kg is None:
            return
        self._apply(max(0.0, self.weight_kg - self._anchor.weight_kg))

    def _reanchor(self) -> None:
        self._anchor = _Anchor(
            weight_kg=self.weight_kg if self.weight_kg is not None else 0.0,
            dispensed_kg={k: v.dispensed_kg for k, v in self.silos.items()},
            drawn_kg={k: v.drawn_kg for k, v in self.silos.items()},
        )
        self._unattributed_base = self.unattributed_kg

    # ---------------------------------------------------------------- flow

    def flow_kgps(self, now: float) -> float:
        """Least-squares slope of the recent weight history, in kg/s."""
        if self.stale(now) or len(self._history) < 3:
            return 0.0
        times = [t for t, _ in self._history]
        span = times[-1] - times[0]
        if span <= 0.0:
            return 0.0
        mean_t = sum(times) / len(times)
        mean_w = sum(w for _, w in self._history) / len(self._history)
        num = sum((t - mean_t) * (w - mean_w) for t, w in self._history)
        den = sum((t - mean_t) ** 2 for t in times)
        if den <= 0.0:
            return 0.0
        slope = num / den
        # Below the noise floor of the scale over this window, call it zero.
        return slope if slope > self.settle_kg / self.flow_window_sec else 0.0

    def stale(self, now: float) -> bool:
        if self.last_weight_at is None:
            return True
        return (now - self.last_weight_at) > self.stale_after_sec

    # ------------------------------------------------------------ snapshot

    def snapshot(self, now: float) -> dict:
        """The payload published on /silo/status."""
        flow = self.flow_kgps(now)
        open_silos = [s for s in self.silos.values() if s.is_open]
        total_open = sum(s.gate_open_pct for s in open_silos)

        silos = []
        for silo in self.silos.values():
            spec = silo.spec
            share = (silo.gate_open_pct / total_open) if total_open > 0 else 0.0
            entry = {
                'id': spec.silo_id,
                'name': spec.name,
                'feed': spec.feed,
                'x': spec.x,
                'y': spec.y,
                'fill_pct': round(silo.fill_pct, 2),
                'capacity_kg': spec.capacity_kg,
                'gate_open_pct': round(silo.gate_open_pct, 1),
                'flow_kgps': round(flow * share, 3),
                'dispensed_kg': round(silo.dispensed_kg, 3),
                'drawn_since_refill_kg': round(silo.drawn_kg, 3),
                'target_kg': spec.target_kg,
                'state': silo.state(),
            }
            if spec.temp_c is not None:
                entry['temp_c'] = spec.temp_c
            silos.append(entry)

        dispensed = sum(s.dispensed_kg for s in self.silos.values())
        target = sum(s.spec.target_kg for s in self.silos.values())
        active = next((s.spec.silo_id for s in open_silos), None)

        return {
            'active': active,
            'batch': {
                'name': self.batch_name,
                'target_kg': round(target, 3),
                'dispensed_kg': round(dispensed, 3),
                'progress_pct': round(100.0 * dispensed / target, 1) if target > 0 else 0.0,
            },
            'mixer_kg': round(self.weight_kg, 3) if self.weight_kg is not None else None,
            'silos': silos,
            'provenance': {
                # Which of these numbers came off a sensor, and which did not.
                'gate_open_pct': 'commanded',
                'fill_pct': 'estimated: configured start level minus dispensed',
                'dispensed_kg': 'load cell',
                'flow_kgps': 'load cell',
                'temp_c': 'configured',
                'weight_stale': self.stale(now),
                'ambiguous_attribution': len(open_silos) > 1,
                'unattributed_kg': round(self.unattributed_kg, 3),
            },
        }


def specs_from_config(config: dict) -> tuple[list[SiloSpec], str]:
    """Build the silo list from a parsed silos.yaml.

    Raises ValueError rather than filling in defaults for anything that would
    silently misreport a weight: an unnamed silo, a missing capacity, or a
    start level above the capacity.
    """
    entries = config.get('silos')
    if not entries:
        raise ValueError('silos.yaml: no silos defined')

    specs: list[SiloSpec] = []
    seen: set[str] = set()
    for index, entry in enumerate(entries):
        silo_id = str(entry.get('id', '')).strip()
        if not silo_id:
            raise ValueError(f'silos.yaml: silo {index} has no id')
        if silo_id in seen:
            raise ValueError(f'silos.yaml: duplicate silo id {silo_id!r}')
        seen.add(silo_id)

        capacity = float(entry.get('capacity_kg', 0.0))
        if capacity <= 0.0:
            raise ValueError(f'silos.yaml: {silo_id} needs a positive capacity_kg')
        start = float(entry.get('start_kg', capacity))
        if start > capacity:
            raise ValueError(
                f'silos.yaml: {silo_id} start_kg {start} exceeds capacity {capacity}')

        specs.append(SiloSpec(
            silo_id=silo_id,
            name=str(entry.get('name', f'Silo {silo_id}')),
            feed=str(entry.get('feed', 'silage')),
            x=float(entry.get('x', 0.0)),
            y=float(entry.get('y', 0.0)),
            capacity_kg=capacity,
            start_kg=start,
            target_kg=float(entry.get('target_kg', 0.0)),
            temp_c=(float(entry['temp_c']) if entry.get('temp_c') is not None else None),
        ))

    batch_name = str(config.get('batch', {}).get('name', 'Ration'))
    return specs, batch_name
