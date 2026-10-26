"""The run the fake robot performs, as a plain stepper.

One ``step(dt)`` advances everything a batch involves: the base drives the
planned path, the valve in front of the active silo opens, the mixer gains
weight on the load cell, and when the ration is complete the mixer motors
run. No rclpy here either -- the node in ``fake_stack.py`` reads the
attributes off this object and turns them into messages, and the tests drive
it with a fixed dt and assert on the numbers.

What this fakes and how faithfully:

* **The base** is a unicycle integrated at the control rate, with no slip and
  no odometry drift. A real Create 3 drifts, which is the whole reason AMCL
  exists; the fake publishes odom and the map->odom transform as if
  localisation had already corrected it, because the page's job is to show
  where the robot is, not to rehearse a localisation failure.
* **The valves** are the Pi's three PCA9685 servos. Their angles come out of
  ``raspberry/data/valve_calibration.json`` by interpolation, exactly as
  ``valve_controller.set_percent`` does it, so ``/valveN/angle`` carries the
  numbers the real controller would publish.
* **The fourth silo** has no valve. The hardware has three, plus the ESP32's
  door servo, so the fourth silo is dispensed through ``/door/position``.
  Pretending there is a ``valve4`` would be the one lie that costs somebody
  an afternoon.
* **The load cell** is the only sensor in the loop that matters: weight grows
  while an outlet is open, at a flow rate set by how far it is open, with
  noise on top. That makes ``silo_status``'s attribution -- anchor on open,
  credit the gain -- do real work rather than being handed its answer.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field

from .arena import Arena

#: Create 3 limits, near enough. Nav2's ``max_vel_x`` is lower than the
#: hardware's 0.46 m/s, and a fake that drives faster than the real robot
#: makes a plan look better than it is.
MAX_LINEAR = 0.26
MAX_ANGULAR = 1.0

#: How close to a waypoint counts as reached, and how close to the standoff
#: pose counts as arrived.
WAYPOINT_TOLERANCE = 0.08
GOAL_TOLERANCE = 0.12

#: Full open on one outlet, in kg/s. Set so a 6 kg leg takes about half a
#: minute: long enough to watch the attribution work, short enough that a
#: demo gets through a batch.
FULL_FLOW_KGPS = 0.22

#: Load cell noise, one standard deviation in kg. An HX711 under a mixer with
#: four cells is about this good once the median filter has run.
WEIGHT_NOISE_KG = 0.012

#: The opening is tapered down over the last of a leg, the way a real
#: dispenser avoids overshooting a target by slamming a gate shut late.
TAPER_KG = 0.6
MIN_OPEN_PCT = 18.0

#: How long the mixer runs once the ration is loaded, and the duty it runs at.
MIX_SECONDS = 20.0
MIX_DUTY = 0.65

#: Seconds the fake sits on DONE before starting the next batch, so a page
#: left open overnight keeps having something to show.
RESTART_SECONDS = 8.0


#: The three servos on the Pi's PCA9685, with the angles out of
#: ``raspberry/data/valve_calibration.json``. Channels 13, 14 and 15, open
#: and closed as measured -- note two of the three close at a *higher* angle
#: than they open at, which is why nothing here assumes a direction.
DEFAULT_VALVES = [
    {'name': 'valve1', 'channel': 13, 'open': 140.0, 'closed': 285.0},
    {'name': 'valve2', 'channel': 14, 'open': 110.0, 'closed': -60.0},
    {'name': 'valve3', 'channel': 15, 'open': 55.0, 'closed': 230.0},
]

#: Used when ``silos.yaml`` cannot be found, so the fake still runs from a
#: checkout that has not been built. Kept in step with that file by
#: test_mission.py, which reads both.
FALLBACK_SILOS = [
    {'id': 'S1', 'name': 'Silo 1', 'feed': 'silage', 'x': -0.60, 'y': 1.05,
     'capacity_kg': 240.0, 'start_kg': 206.0, 'target_kg': 6.0},
    {'id': 'S2', 'name': 'Silo 2', 'feed': 'maize', 'x': 0.25, 'y': 1.05,
     'capacity_kg': 240.0, 'start_kg': 187.0, 'target_kg': 4.0},
    {'id': 'S3', 'name': 'Silo 3', 'feed': 'concentrate', 'x': 1.10,
     'y': 1.05, 'capacity_kg': 120.0, 'start_kg': 55.0, 'target_kg': 1.5},
    {'id': 'S4', 'name': 'Silo 4', 'feed': 'mineral', 'x': 1.95, 'y': 1.05,
     'capacity_kg': 60.0, 'start_kg': 5.4, 'target_kg': 0.3},
]


@dataclass
class Valve:
    """One PCA9685 servo, as the Pi's valve_controller sees it."""

    name: str
    channel: int
    open_angle: float
    closed_angle: float
    percent: float = 0.0

    @property
    def angle(self) -> float:
        """The angle the controller would command for this opening.

        ``valve_controller.set_percent`` interpolates closed->open linearly,
        and the calibration file has open < closed on two of the three
        channels, so this must not assume a direction.
        """
        return (self.closed_angle
                + (self.open_angle - self.closed_angle) * self.percent / 100.0)


@dataclass
class Outlet:
    """Where a silo's feed comes out, and what commands it.

    ``kind`` is 'valve' or 'door'. The door is the ESP32's servo and is
    commanded in 0..1 on /door/position rather than 0..100 percent, which is
    why the two are not one type.
    """

    silo_id: str
    kind: str
    valve: Valve | None = None
    door_position: float = 0.0

    @property
    def open_pct(self) -> float:
        if self.kind == 'valve' and self.valve is not None:
            return self.valve.percent
        return self.door_position * 100.0

    def set_open_pct(self, percent: float) -> None:
        percent = max(0.0, min(100.0, percent))
        if self.kind == 'valve' and self.valve is not None:
            self.valve.percent = percent
        else:
            self.door_position = percent / 100.0


@dataclass
class SiloRun:
    """A silo's configuration plus what this batch has taken out of it."""

    silo_id: str
    name: str
    feed: str
    x: float
    y: float
    capacity_kg: float
    start_kg: float
    target_kg: float
    dispensed_kg: float = 0.0
    drawn_since_refill_kg: float = 0.0
    flow_kgps: float = 0.0
    temp_c: float = 18.0
    faulted: bool = False

    @property
    def fill_pct(self) -> float:
        if self.capacity_kg <= 0:
            return 0.0
        level = max(0.0, self.start_kg - self.drawn_since_refill_kg)
        return max(0.0, min(100.0, 100.0 * level / self.capacity_kg))


@dataclass
class Mission:
    """A whole fake run. Call ``step(dt)`` at the control rate."""

    arena: Arena
    silos: list[SiloRun]
    outlets: dict[str, Outlet]
    batch_name: str = 'Morning ration · Pen A'
    rng: random.Random = field(default_factory=lambda: random.Random(7))

    # base state
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    v: float = 0.0
    w: float = 0.0

    # run state
    state: str = 'IDLE'
    active: str | None = None
    queue: list[str] = field(default_factory=list)
    plan: list[tuple[float, float]] = field(default_factory=list)
    local_plan: list[tuple[float, float]] = field(default_factory=list)
    goal: tuple[float, float] | None = None
    waypoint: int = 0
    elapsed: float = 0.0
    state_elapsed: float = 0.0

    # plant state
    mixer_kg: float = 0.0
    motors: list[float] = field(default_factory=lambda: [0.0, 0.0])
    unattributed_kg: float = 0.0
    anchor_kg: float | None = None
    anchor_silo: str | None = None

    # base telemetry
    battery_pct: float = 0.94
    left_ticks: int = 0
    right_ticks: int = 0
    teleop_until: float = 0.0
    teleop: tuple[float, float] = (0.0, 0.0)

    def __post_init__(self) -> None:
        if not self.queue:
            self.start_batch()

    # ------------------------------------------------------------- the run

    def start_batch(self) -> None:
        """Reset the ration. Levels are untouched: a new batch does not
        refill anything, which is the same contract /silo/command carries."""
        for silo in self.silos:
            silo.dispensed_kg = 0.0
            silo.flow_kgps = 0.0
        for outlet in self.outlets.values():
            outlet.set_open_pct(0.0)
        self.mixer_kg = 0.0
        self.unattributed_kg = 0.0
        self.queue = [s.silo_id for s in self.silos
                      if s.target_kg > 0 and not s.faulted]
        self.active = None
        self.motors = [0.0, 0.0]
        self._enter('IDLE')

    def _enter(self, state: str) -> None:
        self.state = state
        self.state_elapsed = 0.0

    def silo(self, silo_id: str) -> SiloRun:
        return next(s for s in self.silos if s.silo_id == silo_id)

    @property
    def target_kg(self) -> float:
        return sum(s.target_kg for s in self.silos)

    @property
    def open_outlets(self) -> list[Outlet]:
        return [o for o in self.outlets.values() if o.open_pct > 0.5]

    def standoff(self, silo: SiloRun) -> tuple[float, float]:
        """Where the robot parks to be filled: half a metre in front of the
        silo, on the aisle side. The silo body is a solid in the arena, so a
        goal on the silo itself would be snapped somewhere arbitrary."""
        return (silo.x, silo.y - 0.62)

    # ---------------------------------------------------------------- step

    def step(self, dt: float) -> None:
        self.elapsed += dt
        self.state_elapsed += dt

        if self.elapsed < self.teleop_until:
            # Somebody is driving. The run waits rather than fighting them for
            # the wheels, which is what the real stack does when twist_mux
            # gives teleop priority over Nav2.
            self.v, self.w = self.teleop
            self.yaw = _wrap(self.yaw + self.w * dt)
            self.x += self.v * math.cos(self.yaw) * dt
            self.y += self.v * math.sin(self.yaw) * dt
            if self.arena.occupied(self.x, self.y):
                # Back out of the wall it was just driven into. A fake robot
                # inside a solid makes every range reading nonsense.
                self.x -= self.v * math.cos(self.yaw) * dt
                self.y -= self.v * math.sin(self.yaw) * dt
                self.v = 0.0
            self._step_weight(dt)
            self._step_base_telemetry(dt)
            return

        if self.state == 'IDLE':
            self._step_idle()
        elif self.state == 'NAVIGATING':
            self._step_navigating(dt)
        elif self.state == 'DISPENSING':
            self._step_dispensing(dt)
        elif self.state == 'MIXING':
            self._step_mixing(dt)
        elif self.state == 'DONE':
            if self.state_elapsed > RESTART_SECONDS:
                self.start_batch()

        self._step_weight(dt)
        self._step_base_telemetry(dt)

    def _step_idle(self) -> None:
        if not self.queue:
            self._enter('MIXING')
            return
        self.active = self.queue.pop(0)
        silo = self.silo(self.active)
        self.goal = self.standoff(silo)
        self.plan = self.arena.plan((self.x, self.y), self.goal)
        self.waypoint = 1 if len(self.plan) > 1 else 0
        self._enter('NAVIGATING')

    def _step_navigating(self, dt: float) -> None:
        if not self.plan or self.goal is None:
            # No route. Say so by stalling here rather than teleporting: a
            # page that shows a robot sliding through a wall teaches nobody
            # anything about the plan that failed.
            self.v = self.w = 0.0
            return

        gx, gy = self.goal
        if math.hypot(gx - self.x, gy - self.y) < GOAL_TOLERANCE:
            self.v = self.w = 0.0
            self.local_plan = []
            self._enter('DISPENSING')
            self._anchor(self.active)
            return

        while (self.waypoint < len(self.plan) - 1
               and math.hypot(self.plan[self.waypoint][0] - self.x,
                              self.plan[self.waypoint][1] - self.y)
               < WAYPOINT_TOLERANCE):
            self.waypoint += 1

        tx, ty = self.plan[self.waypoint]
        self._drive_toward(tx, ty, dt)
        # The local plan is the next metre or so of the global one, which is
        # near enough what the controller's own preview looks like on the
        # real robot's /local_plan.
        self.local_plan = self.plan[self.waypoint:self.waypoint + 20]

    def _drive_toward(self, tx: float, ty: float, dt: float) -> None:
        heading = math.atan2(ty - self.y, tx - self.x)
        error = math.atan2(math.sin(heading - self.yaw),
                           math.cos(heading - self.yaw))
        self.w = max(-MAX_ANGULAR, min(MAX_ANGULAR, 2.2 * error))
        # Turn first, then drive: a differential base that tries both at once
        # cuts corners, and the page would show it leaving the plan.
        turning = abs(error) > 0.45
        self.v = 0.0 if turning else MAX_LINEAR * max(0.25, math.cos(error))
        self.yaw = _wrap(self.yaw + self.w * dt)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt

    def _step_dispensing(self, dt: float) -> None:
        if self.active is None:
            self._enter('IDLE')
            return
        silo = self.silo(self.active)
        outlet = self.outlets[self.active]
        remaining = silo.target_kg - silo.dispensed_kg
        if remaining <= 0.0:
            outlet.set_open_pct(0.0)
            silo.flow_kgps = 0.0
            self._release_anchor()
            self.active = None
            self._enter('IDLE')
            return
        # Taper so the last of a leg arrives slowly. Without it the target is
        # always overshot by one timestep's worth of full flow.
        fraction = min(1.0, remaining / TAPER_KG)
        outlet.set_open_pct(max(MIN_OPEN_PCT, 100.0 * fraction))

    def _step_mixing(self, dt: float) -> None:
        self.motors = [MIX_DUTY, -MIX_DUTY]
        if self.state_elapsed > MIX_SECONDS:
            self.motors = [0.0, 0.0]
            self._enter('DONE')

    # -------------------------------------------------------- the scale

    def _anchor(self, silo_id: str | None) -> None:
        self.anchor_kg = self.mixer_kg
        self.anchor_silo = silo_id

    def _release_anchor(self) -> None:
        self.anchor_kg = None
        self.anchor_silo = None

    def _step_weight(self, dt: float) -> None:
        """Feed falls while an outlet is open, and the scale reads the lot.

        Note what is *not* here: nothing writes ``dispensed_kg`` from the
        commanded opening. The weight moves, and dispensed_kg is read back
        off the weight, so the fake exercises the same attribution the real
        silo_status does rather than agreeing with it by construction.
        """
        gained = 0.0
        for outlet in self.open_outlets:
            rate = FULL_FLOW_KGPS * outlet.open_pct / 100.0
            silo = self.silo(outlet.silo_id)
            available = max(0.0, silo.start_kg - silo.drawn_since_refill_kg)
            delivered = min(rate * dt, available)
            silo.drawn_since_refill_kg += delivered
            gained += delivered

        self.mixer_kg = max(0.0, self.mixer_kg + gained)

        if self.anchor_silo is not None and self.anchor_kg is not None:
            silo = self.silo(self.anchor_silo)
            silo.dispensed_kg = max(0.0, self.mixer_kg - self.anchor_kg)
            silo.flow_kgps = gained / dt if dt > 0 else 0.0
        elif gained > 0:
            # Weight with no anchor is feed nobody asked for. The real
            # tracker reports it rather than crediting it; so does this.
            self.unattributed_kg += gained

        for silo in self.silos:
            if self.anchor_silo != silo.silo_id:
                silo.flow_kgps = 0.0

    def weight_reading(self) -> float:
        """What the HX711 says, noise and all. Never negative: the real
        driver's tare puts the empty bowl at zero and the cells cannot read
        through it."""
        return max(0.0, self.mixer_kg + self.rng.gauss(0.0, WEIGHT_NOISE_KG))

    def cell_readings(self) -> list[float]:
        """Four cells under an unevenly loaded bowl, summing to the total."""
        share = (0.27, 0.24, 0.26, 0.23)
        total = self.weight_reading()
        return [total * s for s in share]

    # ----------------------------------------------------- base telemetry

    def _step_base_telemetry(self, dt: float) -> None:
        # 3.4 Ah at a couple of amps: a batch is a few percent, so the number
        # visibly moves over a demo without running flat during one.
        drain = 0.00035 if abs(self.v) > 0.01 else 0.00012
        self.battery_pct = max(0.05, self.battery_pct - drain * dt)
        # 508.8 ticks/rev, 72 mm wheels, 235 mm track -- the Create 3's own
        # numbers, so wheel_ticks is consistent with odom.
        per_metre = 508.8 / (math.pi * 0.072)
        left = (self.v - self.w * 0.1175) * dt * per_metre
        right = (self.v + self.w * 0.1175) * dt * per_metre
        self.left_ticks += int(round(left))
        self.right_ticks += int(round(right))

    def command_velocity(self, linear: float, angular: float) -> None:
        """A /Team2/cmd_vel arriving from outside.

        Honoured for a moment and then forgotten, which is what the dashboard's
        E-stop needs: a zero Twist stops the fake, and the run picks itself up
        again instead of needing a restart.
        """
        self.teleop = (max(-MAX_LINEAR, min(MAX_LINEAR, linear)),
                       max(-MAX_ANGULAR, min(MAX_ANGULAR, angular)))
        self.teleop_until = self.elapsed + 0.6
        if linear == 0.0 and angular == 0.0:
            self.v = self.w = 0.0
            for outlet in self.outlets.values():
                outlet.set_open_pct(0.0)
            self._release_anchor()
            self.active = None
            self._enter('IDLE')

    # ------------------------------------------------- operator commands

    def operator_gate(self, silo_id: str, open_pct: float) -> None:
        """``/silo/gate_cmd``: open one outlet and credit it from now on."""
        outlet = self.outlets[silo_id]
        outlet.set_open_pct(open_pct)
        if outlet.open_pct > 0.5:
            self.active = silo_id
            self._anchor(silo_id)
            self._enter('DISPENSING')
        elif self.active == silo_id:
            self._release_anchor()
            self.active = None
            self._enter('IDLE')

    def close_all(self) -> None:
        """``/silo/command close_all``: shut every outlet, keep the totals."""
        for outlet in self.outlets.values():
            outlet.set_open_pct(0.0)
        self._release_anchor()
        self.active = None
        self._enter('IDLE')

    def refill(self, silo_id: str) -> None:
        """``/silo/command refill``: the silo is back at its start level.

        Only ``drawn_since_refill_kg`` is reset. ``dispensed_kg`` is this
        batch's delivery and a refill does not undeliver it.
        """
        self.silo(silo_id).drawn_since_refill_kg = 0.0

    def set_fault(self, silo_id: str, faulted: bool) -> None:
        silo = self.silo(silo_id)
        silo.faulted = faulted
        if faulted:
            self.outlets[silo_id].set_open_pct(0.0)
            if silo_id in self.queue:
                self.queue.remove(silo_id)
            if self.active == silo_id:
                self._release_anchor()
                self.active = None
                self._enter('IDLE')

    # ------------------------------------------------------- the snapshot

    def silo_status(self) -> dict:
        """The ``/silo/status`` payload, in the schema dashboard/README.md
        documents -- including the provenance block, because a fake that
        dropped it would let the page forget to render it."""
        open_count = len(self.open_outlets)
        return {
            'active': self.active,
            'batch': {'name': self.batch_name, 'target_kg': round(self.target_kg, 2)},
            'mixer_kg': round(self.mixer_kg, 3),
            'silos': [self._silo_entry(s) for s in self.silos],
            'provenance': {
                'gate_open_pct': 'commanded',
                'fill_pct': 'estimated: configured start level minus dispensed',
                'dispensed_kg': 'load cell',
                'weight_stale': False,
                'ambiguous_attribution': open_count > 1,
                'unattributed_kg': round(self.unattributed_kg, 3),
                'source': 'imdl_fake_robot: simulated, no hardware attached',
            },
        }

    def _silo_entry(self, silo: SiloRun) -> dict:
        outlet = self.outlets[silo.silo_id]
        if silo.faulted:
            state = 'fault'
        elif silo.silo_id == self.active:
            state = 'dispensing'
        elif silo.silo_id in self.queue:
            state = 'queued'
        elif silo.target_kg <= 0:
            state = 'idle'
        elif silo.fill_pct < 12.0:
            state = 'low'
        else:
            state = 'done'
        return {
            'id': silo.silo_id,
            'name': silo.name,
            'feed': silo.feed,
            'x': silo.x,
            'y': silo.y,
            'fill_pct': round(silo.fill_pct, 1),
            'capacity_kg': silo.capacity_kg,
            'gate_open_pct': round(outlet.open_pct, 1),
            'flow_kgps': round(silo.flow_kgps, 3),
            'dispensed_kg': round(silo.dispensed_kg, 3),
            'target_kg': silo.target_kg,
            'state': state,
            'drawn_since_refill_kg': round(silo.drawn_since_refill_kg, 3),
            'temp_c': round(silo.temp_c, 1),
            'outlet': outlet.kind,
        }


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def build_mission(silo_config: list[dict], valve_config: list[dict],
                  batch_name: str, arena: Arena) -> Mission:
    """Wire the parsed config into a Mission.

    Silos are matched to valves in order, and any silo past the last valve
    gets the ESP32 door. Three valves and four silos is what the hardware
    actually is.
    """
    silos = [SiloRun(silo_id=s['id'], name=s.get('name', s['id']),
                     feed=s.get('feed', 'silage'), x=float(s['x']),
                     y=float(s['y']),
                     capacity_kg=float(s.get('capacity_kg', 100.0)),
                     start_kg=float(s.get('start_kg', 80.0)),
                     target_kg=float(s.get('target_kg', 0.0)),
                     temp_c=float(s.get('temp_c', 18.0)))
             for s in silo_config]

    outlets: dict[str, Outlet] = {}
    for index, silo in enumerate(silos):
        if index < len(valve_config):
            spec = valve_config[index]
            outlets[silo.silo_id] = Outlet(
                silo_id=silo.silo_id, kind='valve',
                valve=Valve(name=spec['name'], channel=int(spec['channel']),
                            open_angle=float(spec['open']),
                            closed_angle=float(spec['closed'])))
        else:
            outlets[silo.silo_id] = Outlet(silo_id=silo.silo_id, kind='door')

    return Mission(arena=arena, silos=silos, outlets=outlets,
                   batch_name=batch_name)
