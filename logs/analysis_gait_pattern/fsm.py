"""Line-for-line Python port of src/gait_fsm.cpp (GaitEventFSM), contact-HS path
and legacy trough path, for offline replay of logged IMU samples."""
import math
from collections import deque

STANCE, SWING = 0, 1


def ms_to_samples(ms, fs):
    n = int(ms * fs / 1000.0 + 0.5)
    return n if n > 0 else 1


class Peak:
    def __init__(self):
        self.reset()

    def reset(self):
        self.armed = False
        self.min_value = 0.0
        self.min_ts = 0.0


def update_peak(d, value, ts, thr):
    """Returns peak ts or None."""
    if not d.armed:
        if value <= thr:
            d.armed = True
            d.min_value = value
            d.min_ts = ts
        return None
    if value < d.min_value:
        d.min_value = value
        d.min_ts = ts
    if value > thr:
        d.armed = False
        return d.min_ts
    return None


class FSM:
    def __init__(self, p, foot):
        fs = p["fs"]
        self.fs = fs
        self.foot = foot
        self.p = p
        self.state = STANCE
        self.hs_thr = p["hs_threshold"]
        self.to_thr = p["to_threshold"]
        self.min_swing = max(1, int(p["min_swing_dwell_ms"] / (1000.0 / fs) + 0.5))
        self.timeout = max(1, int(p["state_timeout_ms"] / (1000.0 / fs) + 0.5))
        self.win = max(1, p["ma_window"])
        self.ma_delay = ((self.win - 1) // 2) * (1.0 / fs)
        self.buf = deque()
        self.contact = p["contact"]
        c = p["hs_contact"]
        self.c = c
        self.swing_run_needed = ms_to_samples(c["swing_min_ms"], fs)
        self.holdoff = ms_to_samples(c["jerk_holdoff_ms"], fs)
        self.flat_min = ms_to_samples(c["flat_min_ms"], fs)
        self.settle_to = ms_to_samples(c["settle_timeout_ms"], fs)
        self.flat_reset = ms_to_samples(c["flat_reset_ms"], fs)
        self.to_offset = p["to_event_offset_ms"] / 1000.0
        self.to_infl = p["to_inflection"]
        self.infl_ratio = p["to_inflection_ratio"]
        self.infl_min = ms_to_samples(p["to_inflection_min_armed_ms"], fs)
        s = p["stance_events"]
        self.sev_on = s["enabled"]
        self.sev = s
        self.ff_min = ms_to_samples(s["ff_min_ms"], fs)
        self.ho_min = ms_to_samples(s["ho_min_ms"], fs)
        self.ho_max = ms_to_samples(s["ho_max_after_hs_ms"], fs)
        # state
        self.dwell = 0
        self.last_hs = None
        self.recent_cycle = 0.0
        self.to_det = Peak()
        self.hs_det = Peak()
        self.swing_samples = 0
        self.swing_gyro_run = 0
        self.swing_evidence = False
        self.evidence_samples = 0
        self.swing_peak = 0.0
        self.stance_settled = True
        self.flat_run = 0
        self.to_armed = False
        self.to_min_slope = 0.0
        self.to_armed_samples = 0
        self.prev_gf = None
        self.reset_sub()

    def reset_sub(self):
        self.hs_in_stance = False
        self.ff_run = 0
        self.ff_seen = False
        self.ho_run = 0
        self.ho_seen = False

    def reset_infl(self):
        self.to_armed = False
        self.to_min_slope = 0.0
        self.to_armed_samples = 0

    def enter_swing(self):
        self.state = SWING
        self.swing_samples = 0
        self.dwell = 0
        self.swing_gyro_run = 0
        self.swing_evidence = False
        self.flat_run = 0
        self.hs_det.reset()
        self.reset_infl()
        self.reset_sub()

    def step(self, gz, t):
        """Returns (label, event_t, detail, gyro_used, gyro_f) ; label '' if none."""
        if self.foot == "Left":
            gz = -gz
        self.buf.append(gz)
        if len(self.buf) > self.win:
            self.buf.popleft()
        gf = sum(self.buf) / len(self.buf)
        slope = (gf - self.prev_gf) if self.prev_gf is not None else 0.0
        self.prev_gf = gf
        self.dwell += 1
        self.gz, self.gf = gz, gf

        to = self.timeout
        if self.recent_cycle > 0:
            cyc = int(1.5 * self.recent_cycle * self.fs)
            if cyc > to:
                to = cyc
        if self.dwell > to:
            self.to_det.reset(); self.hs_det.reset()
            self.swing_samples = 0; self.dwell = 0; self.recent_cycle = 0.0
            self.last_hs = None; self.swing_gyro_run = 0; self.swing_evidence = False
            self.stance_settled = True; self.flat_run = 0
            self.reset_infl(); self.reset_sub(); self.prev_gf = None
            self.state = STANCE
            return ("RESET", t, "timeout")
        if self.contact:
            return self.step_contact(gz, gf, slope, t)
        # legacy trough path
        if self.state == STANCE:
            pk = update_peak(self.to_det, gf, t, self.to_thr)
            if pk is not None:
                self.state = SWING; self.swing_samples = 0; self.dwell = 0
                self.hs_det.reset()
                return ("TO", pk - self.ma_delay, "trough")
        else:
            self.swing_samples += 1
            pk = update_peak(self.hs_det, gf, t, self.hs_thr)
            if pk is not None and self.swing_samples >= self.min_swing:
                ths = pk - self.ma_delay
                if self.last_hs is not None:
                    self.recent_cycle = ths - self.last_hs
                self.last_hs = ths
                self.state = STANCE; self.dwell = 0; self.to_det.reset()
                return ("HS", ths, "")
        return ("", t, "")

    def step_contact(self, gr, gf, slope, t):
        c = self.c
        self.flat_run = self.flat_run + 1 if abs(gf) < c["flat_gyro_max"] else 0
        self.swing_gyro_run = self.swing_gyro_run + 1 if gr > c["swing_gyro_min"] else 0
        ev = ("", t, "")
        if self.state == STANCE:
            if not self.stance_settled:
                if self.flat_run >= self.flat_min or self.dwell >= self.settle_to:
                    self.stance_settled = True
                    self.to_det.reset()
                self.swing_gyro_run = 0
            else:
                fired = False
                if self.to_infl:
                    if not self.to_armed and gf <= self.to_thr:
                        self.to_armed = True
                        self.to_min_slope = slope
                        self.to_armed_samples = 0
                    if self.to_armed:
                        self.to_armed_samples += 1
                        self.to_min_slope = min(self.to_min_slope, slope)
                        if (self.to_armed_samples >= self.infl_min and
                                slope > self.infl_ratio * self.to_min_slope and
                                slope < 0.0 and gf < self.to_thr):
                            self.enter_swing()
                            self.to_det.reset()
                            ev = ("TO", t, "inflection")
                            fired = True
                if not fired:
                    pk = update_peak(self.to_det, gf, t, self.to_thr)
                    if pk is not None:
                        ev = ("TO", pk - self.ma_delay + self.to_offset, "trough")
                        self.enter_swing()
                    elif self.swing_gyro_run >= self.swing_run_needed:
                        ev = ("SWING", t, "")
                        self.enter_swing()
                        self.swing_evidence = True
                        self.evidence_samples = 0
                        self.swing_peak = gr
        else:
            self.swing_samples += 1
            hs = False
            hs_why = ""
            if not self.swing_evidence:
                if self.swing_gyro_run >= self.swing_run_needed:
                    self.swing_evidence = True
                    self.evidence_samples = 0
                    self.swing_peak = gr
            else:
                self.evidence_samples += 1
                self.swing_peak = max(self.swing_peak, gr)
                jerk_ok = c["jerk_threshold"] <= 0.0  # accel test disabled in these configs
                cap_ok = c["contact_gyro_max"] <= 0.0 or gr < c["contact_gyro_max"]
                impact = (jerk_ok and cap_ok and gr < self.swing_peak - c["jerk_gyro_drop"]
                          and self.evidence_samples >= self.holdoff)
                if impact:
                    hs, hs_why = True, "drop"
                elif gr < 0.0:
                    hs, hs_why = True, "zero"
            if hs:
                ev = ("HS", t, hs_why)
                if self.last_hs is not None:
                    self.recent_cycle = t - self.last_hs
                self.last_hs = t
                self.state = STANCE; self.dwell = 0; self.stance_settled = False
                self.flat_run = 0; self.swing_gyro_run = 0; self.swing_evidence = False
                self.to_det.reset(); self.reset_infl(); self.reset_sub()
                self.hs_in_stance = True
            elif self.flat_run >= self.flat_reset:
                ev = ("RESET", t, "flat")
                self.state = STANCE; self.dwell = 0; self.stance_settled = True
                self.swing_gyro_run = 0; self.swing_evidence = False
                self.recent_cycle = 0.0; self.last_hs = None
                self.to_det.reset(); self.hs_det.reset(); self.reset_sub()
        if self.sev_on and ev[0] == "" and self.state == STANCE and self.hs_in_stance:
            s = self.sev
            if not self.ff_seen:
                self.ff_run = self.ff_run + 1 if abs(gr) < s["ff_gyro_max"] else 0
                if self.ff_run >= self.ff_min:
                    self.ff_seen = True
                    ev = ("FF", t, "")
            elif not self.ho_seen and self.dwell <= self.ho_max:
                self.ho_run = self.ho_run + 1 if gf < s["ho_gyro_threshold"] else 0
                if self.ho_run >= self.ho_min:
                    self.ho_seen = True
                    ev = ("HO", t, "")
        return ev


BASE = dict(fs=100.0, hs_threshold=-1.3963, to_threshold=-1.75, min_swing_dwell_ms=330,
            state_timeout_ms=2000, ma_window=5, contact=True,
            to_event_offset_ms=-30, to_inflection=True, to_inflection_ratio=0.5,
            to_inflection_min_armed_ms=30)
HS_COMMON = dict(swing_gyro_min=1.5, swing_min_ms=50, jerk_threshold=0.0, jerk_holdoff_ms=100,
                 flat_gyro_max=0.5, flat_min_ms=100, settle_timeout_ms=400, flat_reset_ms=200)

# current yaml (committed 2026-10-19)
CURRENT = dict(BASE, hs_contact=dict(HS_COMMON, jerk_gyro_drop=2.5, contact_gyro_max=1.0),
               stance_events=dict(enabled=True, ff_gyro_max=0.2, ff_min_ms=50,
                                  ho_gyro_threshold=-0.2, ho_min_ms=10, ho_max_after_hs_ms=1500))
# yaml before 382b66d (2026-10-02 version)
PREVIOUS = dict(BASE, hs_contact=dict(HS_COMMON, jerk_gyro_drop=1.5, contact_gyro_max=2.5),
                stance_events=dict(enabled=True, ff_gyro_max=0.3, ff_min_ms=50,
                                   ho_gyro_threshold=-0.3, ho_min_ms=20, ho_max_after_hs_ms=1500))


def replay(t_arr, gz_arr, params, foot, keep_signal=False):
    fsm = FSM(params, foot)
    events = []  # (label, t_detect, t_event, detail, idx)
    gzs, gfs, states = [], [], []
    for i, (t, g) in enumerate(zip(t_arr, gz_arr)):
        lab, te, det = fsm.step(float(g), float(t))
        if lab:
            events.append((lab, float(t), te, det, i))
        if keep_signal:
            gzs.append(fsm.gz); gfs.append(fsm.gf); states.append(fsm.state)
    return events, (gzs, gfs, states)
