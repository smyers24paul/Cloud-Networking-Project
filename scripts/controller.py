"""Traffic signal controllers for the three-intersection SUMO network (J10, J12, J13).

Schemes
  FTC   Fixed-Time Control: fixed green splits, no offsets.
  CFTC  Coordinated Fixed-Time Control: same splits, offsets for corridor progression.
  LAC   Local-only Adaptive Control: proposed rule with lambda = 0 (no neighbor messages).
  NAC   Neighbor-Aware Adaptive Control: proposed rule with lambda > 0 (neighbor messages).

All four schemes use the same two-phase structure per intersection and the same
yellow (3 s) and all-red (1 s) clearance, set through TraCI every simulation second.

Run one simulation:
  python scripts/controller.py --scheme NAC --pr 0.25 --seed 1 --out results/test
"""
import argparse
import os
import statistics as st
import sys
import xml.etree.ElementTree as ET

# --- locate SUMO / TraCI (pip "eclipse-sumo" or a regular SUMO install) ---------------
def _setup_sumo():
    home = os.environ.get("SUMO_HOME")
    if not home:
        try:
            import sumo  # pip install eclipse-sumo
            home = sumo.SUMO_HOME
        except ImportError:
            for guess in (r"C:\Program Files (x86)\Eclipse\Sumo", r"C:\Program Files\Eclipse\Sumo",
                          "/usr/share/sumo"):
                if os.path.isdir(guess):
                    home = guess
                    break
    if not home:
        sys.exit("SUMO not found. Set the SUMO_HOME environment variable to your SUMO folder.")
    tools = os.path.join(home, "tools")
    if tools not in sys.path:
        sys.path.append(tools)
    exe = "sumo.exe" if os.name == "nt" else "sumo"
    return os.path.join(home, "bin", exe)

SUMO_BIN = _setup_sumo()
import traci  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
# Signal programs are overridden through TraCI, so the static-program network is used for all schemes.
NET = os.path.join(ROOT, "sumo", "test1_fixed.net.xml")
BASE_ROUTES = os.path.join(ROOT, "sumo", "ProbabilityLight.rou.xml")

# --- parameters (reported in the paper) ------------------------------------------------
P = dict(
    T_D=5,          # control (decision) interval, s
    G_MIN=10,       # minimum green, s
    G_MAX=60,       # maximum green, s
    YELLOW=3,       # yellow, s
    ALL_RED=1,      # all-red, s
    H=2.0,          # discharge headway, s per vehicle per lane
    LAMBDA=0.5,     # weight on neighbor reports (NAC)
    T_MSG=10,       # message validity, s
    HORIZON=30,     # look-ahead window for predicted arrivals, s
    ZONE=30.0,      # local sensing range before the stop line, m (detectors 20-40 m)
    V=13.89,        # free-flow speed used for arrival prediction, m/s
    FT_GREEN={"A": 30, "B": 20},   # FTC / CFTC green splits, s
    T_OBS=200,      # observation window for queue length and throughput, s
    END=3600,       # hard simulation limit, s
)

# Two green phases per intersection (state strings follow each junction's link order).
# J10/J12: A = corridor (north-south through J12-J10-J13), B = east-west cross street.
# J13: A = east-west (Lane1/Lane4 incl. turns onto the corridor), B = northbound UR2.
PHASES = {
    "J12": {"A": "GGrrGGrr", "B": "rrGGrrGG"},
    "J10": {"A": "GGrrGGrr", "B": "rrGGrrGG"},
    "J13": {"A": "GGgrrGGG", "B": "rrrGGGrr"},
}
# Edges between signalized intersections: edge -> (upstream sender, downstream receiver)
LINKS = {"RUE2": ("J10", "J12"), "DR2": ("J12", "J10"), "UR2": ("J10", "J13"), "UL2": ("J13", "J10")}
# CFTC offsets (s): northbound progression J12 -> J10 -> J13, ~12 s travel time per link
# (150 m link + 20 m junction at 13.89 m/s). J13 offset makes its phase B start 24 s after J12's A.
CYCLE = P["FT_GREEN"]["A"] + P["FT_GREEN"]["B"] + 2 * (P["YELLOW"] + P["ALL_RED"])
CFTC_OFFSET = {"J12": 0, "J10": 12, "J13": (24 - (P["FT_GREEN"]["A"] + P["YELLOW"] + P["ALL_RED"])) % CYCLE}


def transition_states(cur, nxt):
    """Yellow and all-red strings between two green states (links green in both stay green)."""
    yellow = "".join("y" if c in "Gg" and n == "r" else (c if c in "Gg" else "r") for c, n in zip(cur, nxt))
    allred = "".join(c if (c in "Gg" and n in "Gg") else "r" for c, n in zip(cur, nxt))
    return yellow, allred


def make_routes(pr, path):
    """Write a route file where every flow uses insertion probability pr per second."""
    tree = ET.parse(BASE_ROUTES)
    for flow in tree.getroot().iter("flow"):
        flow.set("probability", f"{pr:.2f}")
    tmp = f"{path}.{os.getpid()}.tmp"
    tree.write(tmp)
    os.replace(tmp, path)  # atomic, safe with parallel runs


class Signal:
    """One intersection's edge controller."""

    def __init__(self, tls, scheme, lam):
        self.tls, self.scheme, self.lam = tls, scheme, lam
        links = traci.trafficlight.getControlledLinks(tls)
        self.lanes = {}
        for ph, state in PHASES[tls].items():
            self.lanes[ph] = sorted({links[i][0][0] for i, s in enumerate(state) if s in "Gg" and links[i]})
        self.edges = {ph: sorted({l.rsplit("_", 1)[0] for l in ls}) for ph, ls in self.lanes.items()}
        self.lane_len = {l: traci.lane.getLength(l) for ls in self.lanes.values() for l in ls}
        self.cur, self.mode, self.t_mode, self.g_plan = "A", "green", 0.0, P["G_MIN"]
        self.inbox = []  # (edge, count, release_time, send_time)
        self.green_log = []  # (phase, green duration) for verification
        traci.trafficlight.setRedYellowGreenState(tls, PHASES[tls]["A"])

    # --- sensing ---------------------------------------------------------------------
    def local_count(self, lane):
        length = self.lane_len[lane]
        return sum(1 for v in traci.lane.getLastStepVehicleIDs(lane)
                   if traci.vehicle.getLanePosition(v) >= length - P["ZONE"])

    def predicted(self, edge, now):
        if self.lam == 0:
            return 0.0
        n = 0
        for e, count, t_rel, t_send in self.inbox:
            if e != edge or now - t_send > P["T_MSG"]:
                continue
            t_zone = t_rel + (traci.lane.getLength(edge + "_0") - P["ZONE"]) / P["V"]
            if now < t_zone <= now + P["HORIZON"]:
                n += count
        return n

    def demand(self, ph, now, exclude=()):
        lanes = [l for l in self.lanes[ph] if l not in exclude]
        q = sum(self.local_count(l) for l in lanes)
        p_hat = sum(self.predicted(e, now) for e in {l.rsplit("_", 1)[0] for l in lanes})
        return q + self.lam * p_hat, len(lanes)

    # --- control -----------------------------------------------------------------------
    def _set(self, state):
        traci.trafficlight.setRedYellowGreenState(self.tls, state)

    def _start_green(self, ph, now):
        self.cur, self.mode, self.t_mode = ph, "green", now
        self._set(PHASES[self.tls][ph])
        if self.scheme in ("LAC", "NAC"):
            d, n = self.demand(ph, now)
            self.g_plan = min(P["G_MAX"], max(P["G_MIN"], P["H"] * d / max(n, 1)))

    def _start_switch(self, now):
        self.green_log.append((self.cur, now - self.t_mode))
        nxt = "B" if self.cur == "A" else "A"
        self.yellow, self.allred = transition_states(PHASES[self.tls][self.cur], PHASES[self.tls][nxt])
        self.next, self.mode, self.t_mode = nxt, "yellow", now
        self._set(self.yellow)

    def step(self, now):
        tau = now - self.t_mode
        if self.mode == "yellow":
            if tau >= P["YELLOW"]:
                self.mode, self.t_mode = "allred", now
                self._set(self.allred)
            return
        if self.mode == "allred":
            if tau >= P["ALL_RED"]:
                self._start_green(self.next, now)
            return
        # green
        if self.scheme in ("FTC", "CFTC"):
            if tau >= P["FT_GREEN"][self.cur]:
                self._start_switch(now)
            return
        if tau >= P["G_MAX"]:
            self._start_switch(now)
            return
        if tau < P["G_MIN"] or int(round(tau)) % P["T_D"] != 0:
            return
        other = "B" if self.cur == "A" else "A"
        d_g, _ = self.demand(self.cur, now)
        d_r, _ = self.demand(other, now, exclude=self.lanes[self.cur])
        if d_r == 0:
            return                      # nobody waiting at red: keep green
        if tau < self.g_plan and d_g > 0:
            return                      # still within planned green
        if d_g > 0 and d_g >= d_r:
            return                      # extend by one control interval
        self._start_switch(now)

    def start_fixed(self, offset):
        """Initialize FTC/CFTC so the cycle is shifted by `offset` seconds."""
        seq = [("green", "A", P["FT_GREEN"]["A"]), ("yellow", "A", P["YELLOW"]), ("allred", "A", P["ALL_RED"]),
               ("green", "B", P["FT_GREEN"]["B"]), ("yellow", "B", P["YELLOW"]), ("allred", "B", P["ALL_RED"])]
        t = (-offset) % CYCLE  # position in own cycle at time 0
        for mode, ph, dur in seq:
            if t < dur:
                nxt = "B" if ph == "A" else "A"
                self.cur, self.mode, self.t_mode = ph, mode, -t
                self.next = nxt
                self.yellow, self.allred = transition_states(PHASES[self.tls][ph], PHASES[self.tls][nxt])
                self._set({"green": PHASES[self.tls][ph], "yellow": self.yellow, "allred": self.allred}[mode])
                if mode != "green":
                    self.cur = ph
                return
            t -= dur


def run(scheme, pr, seed, out_dir, lam=None, gui=False):
    """Run one simulation and return a dict of metrics."""
    os.makedirs(out_dir, exist_ok=True)
    tag = f"{scheme}_pr{pr:.2f}_s{seed}" + (f"_lam{lam:.2f}" if lam is not None else "")
    routes = os.path.join(out_dir, f"routes_pr{pr:.2f}.rou.xml")
    if not os.path.exists(routes):
        make_routes(pr, routes)
    trip_file = os.path.join(out_dir, f"trips_{tag}.xml")
    if lam is None:
        lam = P["LAMBDA"] if scheme == "NAC" else 0.0
    binary = SUMO_BIN
    if gui:
        d, f = os.path.split(SUMO_BIN)
        binary = os.path.join(d, f.replace("sumo", "sumo-gui", 1))
    traci.start([binary, "-n", NET, "-r", routes, "--seed", str(seed),
                 "--tripinfo-output", trip_file, "--no-step-log", "true", "--no-warnings", "true",
                 "--duration-log.disable", "true", "--end", str(P["END"])], label=tag)
    signals = {t: Signal(t, scheme, lam) for t in PHASES}
    if scheme in ("FTC", "CFTC"):
        for t, s in signals.items():
            s.start_fixed(CFTC_OFFSET[t] if scheme == "CFTC" else 0)
    approach_edges = sorted({e for s in signals.values() for es in s.edges.values() for e in es})
    seen, queue_samples, teleports, collisions = {e: set() for e in LINKS}, [], 0, 0
    released = {e: [] for e in LINKS}
    while True:
        traci.simulationStep()
        now = traci.simulation.getTime()
        teleports += traci.simulation.getStartingTeleportNumber()
        collisions += traci.simulation.getCollidingVehiclesNumber()
        # vehicles released onto inter-intersection links (for neighbor messages)
        for e in LINKS:
            for v in traci.edge.getLastStepVehicleIDs(e):
                if v not in seen[e]:
                    seen[e].add(v)
                    released[e].append(now)
        if int(now) % P["T_D"] == 0:            # send one message per link per control interval
            for e, (src, dst) in LINKS.items():
                if released[e]:
                    signals[dst].inbox.append((e, len(released[e]), st.mean(released[e]), now))
                    released[e] = []
            for s in signals.values():
                s.inbox = [m for m in s.inbox if now - m[3] <= P["T_MSG"]]
        for s in signals.values():
            s.step(now)
        if now <= P["T_OBS"]:
            queue_samples.append(st.mean(traci.edge.getLastStepHaltingNumber(e) for e in approach_edges))
        if now > 100 and traci.simulation.getMinExpectedNumber() == 0:
            break
        if now >= P["END"]:
            break
    traci.close()
    return summarize(trip_file, scheme, pr, seed, lam, queue_samples, teleports, collisions)


def summarize(trip_file, scheme, pr, seed, lam, queue_samples, teleports, collisions=0):
    trips = ET.parse(trip_file).getroot().findall("tripinfo")
    g = lambda k: [float(t.get(k)) for t in trips]
    tl = sorted(g("timeLoss"))
    arr = g("arrival")
    return dict(scheme=scheme, pr=pr, seed=seed, lam=lam, vehicles=len(trips),
                delay=st.mean(tl), waiting=st.mean(g("waitingTime")), travel=st.mean(g("duration")),
                stops=st.mean(g("waitingCount")), p95_delay=tl[int(0.95 * (len(tl) - 1))],
                depart_delay=st.mean(g("departDelay")), finish=max(arr),
                throughput=sum(1 for a in arr if a <= P["T_OBS"]),
                queue=st.mean(queue_samples), teleports=teleports, collisions=collisions)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--scheme", choices=["FTC", "CFTC", "LAC", "NAC"], required=True)
    ap.add_argument("--pr", type=float, default=0.25)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--lam", type=float, default=None)
    ap.add_argument("--out", default=os.path.join(ROOT, "results", "single"))
    ap.add_argument("--gui", action="store_true", help="watch the run in sumo-gui")
    a = ap.parse_args()
    print(run(a.scheme, a.pr, a.seed, a.out, a.lam, a.gui))
