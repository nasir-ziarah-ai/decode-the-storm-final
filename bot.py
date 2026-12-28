"""Decode the Storm - SkyFleetController.

Single-file controller. Design in one paragraph:
  * select_fleet: scout-leaning mixed fleet sized from the budget, spread over hubs by pad count.
  * decide: every tick each drone is in one of four situations - carrying cargo, flying a
    recon sweep, flying empty to a hub, or docked and ready. Docked drones evaluate batched
    delivery trips (1-3 orders, every visiting sequence) and are matched greedily by
    value-per-tick. All movement goes through one navigator that compensates wind drift,
    detours around storms and no-fly zones, and refuses any move that would leave the drone
    unable to reach a hub.
"""

from __future__ import annotations

import math
from itertools import combinations, permutations

from skyfleet.helpers import DRONE_SPECS

PW = {"STANDARD": 1.0, "URGENT": 2.0, "CRITICAL": 4.0}

DOCK_R = 25.0
DROP_R = 20.0
CHARGE_RATE = 9.0
DRIFT = 0.35
DIST_K = 0.035
WEIGHT_K = 0.12
STORM_MULT = 2.4
STORM_SPEED = 0.55
NFZ_SPEED = 0.5
NFZ_DRAIN = 6.0
HOVER = 0.6
MAP = 1000.0

# ---- tunable parameters ----------------------------------------------------
P = {
    "M1": 1.16,        # planning battery margin (multiplicative)
    "M0": 3.0,         # planning battery margin (additive)
    "F1": 1.08,        # in-flight return-to-hub margin (multiplicative)
    "F0": 2.5,         # in-flight return-to-hub margin (additive)
    "EARLY": 60.0 / 700.0,
    "LATE": 225.0 / 700.0,
    "CH": 1.0,         # weight of recharge time in trip duration
    "NTOP": 14,
    "NPAIR": 12,
    "NTRI": 8,
    "MAXB": 3,
    "STORM_PAD": 10.0,
    "STORM_NEAR": 45.0,
    "STORM_F": 1.2,
    "SIM": 1,          # verify trips and returns with the forward simulator
    "SIM_TRIG": 2.0,
    "SF1": 1.06,
    "SF0": 1.5,
    "SM1": 1.08,
    "SM0": 2.5,
    "NFZ_PAD": 7.0,
    "NFZ_LOOK": 12,
    "HOR": 14.0,       # demand look-ahead (ticks) for hub attractiveness
    "SUPK": 0.8,
    "ETA0": 6.0,
    "BASEV": 150.0,
    "REPO_GAIN": 1.3,
    "REPO_BATT": 0.5,
    "RWIN": 60.0,
    "RECON_F": 0.6,
    "LAM": 0.6,        # price of one drone-tick, in units of (average order value / 20)
    "RETK": 0.7,       # weight of the flight back from the landing hub to the loading hub
    "MAXB2": 5,        # largest batch after greedy extension
    "WAITK": 20.0,      # a trip must beat waiting this many ticks for a typical order
    "FIT1": 0.7,       # value discount when a drone takes cargo a one-size-smaller class could carry
    "FIT2": 0.5,
    "RELAY": 1,
    "HANDOFF": 1,        # same-tick relay handoff: a later-ordered drone loads cargo unloaded this tick
    "CARRIERS_FIRST": 0, # draft Heavies and Runners before Scouts so carriers act before receivers
    "RELAY_MIN": 200.0,  # a relay must bring the cargo at least this much closer to its drop
    "RELAY_F": 0.8,      # confidence that relayed cargo gets its last-mile flight
    "RELAY_WAIT": 3.0,
    "RELAY_LMK": 1.0,    # share of the time price charged for the last-mile flight of relayed cargo
    "ENDW": 1.0,         # weight of expected waiting (blackout, pad queue) at the landing hub
    "FLEET": "auto",
    "NH": 1,
    "HEAVY_MIN": 800,
    "RFRAC": 0.4,
    "UPG": 1,
}

DEBUG_RAISE = False


def _hyp(dx, dy):
    return math.sqrt(dx * dx + dy * dy)


def _seg_hits(x1, y1, x2, y2, cx, cy, r):
    dx = x2 - x1
    dy = y2 - y1
    l2 = dx * dx + dy * dy
    if l2 <= 1e-12:
        return _hyp(cx - x1, cy - y1) <= r
    t = ((cx - x1) * dx + (cy - y1) * dy) / l2
    if t < 0.0:
        t = 0.0
    elif t > 1.0:
        t = 1.0
    px = x1 + t * dx - cx
    py = y1 + t * dy - cy
    return px * px + py * py <= r * r


def _clamp(v, lo, hi):
    return lo if v < lo else (hi if v > hi else v)


class SkyFleetController:
    # ------------------------------------------------------------------ init
    def __init__(self, config: dict) -> None:
        self.cfg = config
        self.hubs = [dict(h) for h in config.get("hubs", [])]
        self.hub_by_id = {h["id"]: h for h in self.hubs}
        self.max_ticks = int(config.get("max_ticks", 240))
        specs = config.get("drone_specs") or {}
        self.specs = {}
        for k in ("SCOUT", "RUNNER", "HEAVY"):
            src = specs.get(k) if k in specs else DRONE_SPECS[k]
            self.specs[k] = {
                "max_speed": float(src["max_speed"]),
                "max_payload": float(src["max_payload"]),
                "max_battery": float(src["max_battery"]),
                "base_drain": float(src["base_drain"]),
                "sensor_radius": float(src["sensor_radius"]),
            }
        self.wind_known = {}
        for w in config.get("initial_wind_forecast", []) or []:
            self.wind_known[int(w["tick"])] = (float(w["vx"]), float(w["vy"]))
        self.recon = {}
        for z in config.get("initial_recon_zones", []) or []:
            self.recon[str(z["id"])] = dict(z)
        self.recon_done = set()
        self.recon_owner = {}
        self.plan = {}
        self.seen = {}
        self.sum_v = 0.0
        self.hub_arr = {h["id"]: [] for h in self.hubs}
        self.blackouts = {}
        for b in config.get("initial_hub_blackouts", []) or []:
            self.blackouts[str(b["id"])] = (str(b["hub_id"]), int(b["start_tick"]), int(b["end_tick"]))
        self.dcache = {}
        self.side = {}
        self.handoff = {}
        self.didx = {}
        self.wp = {}
        self.padq = {}
        self.reserved = {}
        self.incoming = {}
        self._last_sg = 0.0
        self.tick = 0
        present = set(str(d.get("drone_class")) for d in (config.get("drones") or []))
        self.fleet_classes = sorted(c for c in present if c in self.specs)
        self.caps_below = {}
        for k in ("SCOUT", "RUNNER", "HEAVY"):
            mine = self.specs[k]["max_payload"]
            self.caps_below[k] = sorted(self.specs[c]["max_payload"] for c in present
                                        if c in self.specs and self.specs[c]["max_payload"] < mine - 1e-9)

    # ----------------------------------------------------------------- draft
    def select_fleet(self, config: dict) -> list[dict] | None:
        try:
            return _draft(config)
        except Exception:
            return None

    # ---------------------------------------------------------------- decide
    def decide(self, state: dict) -> list[dict]:
        if DEBUG_RAISE:
            return self._decide(state)
        try:
            return self._decide(state)
        except Exception:
            return self._fallback(state)

    def _fallback(self, state):
        acts = []
        try:
            for d in state.get("drones", []):
                if d.get("crashed"):
                    continue
                best = None
                bd = 1e18
                for h in state.get("hubs", []):
                    dd = _hyp(h["x"] - d["x"], h["y"] - d["y"])
                    if dd < bd:
                        bd = dd
                        best = h
                if best is None:
                    continue
                if bd <= DOCK_R - 0.5:
                    if not d.get("cargo"):
                        acts.append({"type": "CHARGE", "drone_id": d["id"], "hub_id": best["id"]})
                else:
                    acts.append({"type": "MOVE", "drone_id": d["id"],
                                 "x": float(_clamp(best["x"], 0.0, MAP)),
                                 "y": float(_clamp(best["y"], 0.0, MAP))})
        except Exception:
            return []
        return acts

    # ------------------------------------------------------------ world view
    def _ingest(self, state):
        t = int(state["tick"])
        self.tick = t
        self.state = state
        w = state.get("wind") or {"vx": 0.0, "vy": 0.0}
        self.wind_known[t] = (float(w["vx"]), float(w["vy"]))
        for f in state.get("wind_forecast", []) or []:
            self.wind_known[int(f["tick"])] = (float(f["vx"]), float(f["vy"]))
        self.wind_ticks = sorted(self.wind_known)
        self._drift_cache = {}
        self.wx = DRIFT * float(w["vx"])
        self.wy = DRIFT * float(w["vy"])

        self.hstate = {h["id"]: h for h in state["hubs"]}
        for b in state.get("hub_blackouts", []) or []:
            self.blackouts[str(b["id"])] = (str(b["hub_id"]), int(b["start_tick"]), int(b["end_tick"]))

        # storms: (x, y, r_now, r_plan)
        self.storms = []
        for s in state.get("storms", []) or []:
            r = float(s["radius"])
            rp = r
            if s.get("surge_status", "CALM") != "CALM":
                rp = max(r, float(s.get("target_radius", r)))
            self.storms.append((float(s["x"]), float(s["y"]), r, rp))
        # nfz: (x, y, r, start, end, id)
        self.nfzs = []
        for z in state.get("no_fly_zones", []) or []:
            if int(z["end_tick"]) < t:
                continue
            self.nfzs.append((float(z["x"]), float(z["y"]), float(z["radius"]),
                              int(z["start_tick"]), int(z["end_tick"]), str(z["id"])))
        self.nfz_active = [z for z in self.nfzs if z[3] <= t <= z[4]]
        self.nfz_hard = [z for z in self.nfzs if z[3] <= t + 1 and z[4] >= t]

        # predicted storm centres for the next ticks (drift + wind coupling + wall bounce)
        self.storm_traj = []
        hz = 46
        for s in state.get("storms", []) or []:
            sx = float(s["x"])
            sy = float(s["y"])
            svx = float(s.get("vx", 0.0))
            svy = float(s.get("vy", 0.0))
            tr = [(sx, sy)]
            for k in range(1, hz):
                wv = self._wind_raw(t + k)
                nx = sx + svx + 0.15 * wv[0]
                ny = sy + svy + 0.15 * wv[1]
                if nx < 0.0:
                    nx = -nx
                    svx = abs(svx)
                elif nx > MAP:
                    nx = 2.0 * MAP - nx
                    svx = -abs(svx)
                if ny < 0.0:
                    ny = -ny
                    svy = abs(svy)
                elif ny > MAP:
                    ny = 2.0 * MAP - ny
                    svy = -abs(svy)
                sx = _clamp(nx, 0.0, MAP)
                sy = _clamp(ny, 0.0, MAP)
                tr.append((sx, sy))
            self.storm_traj.append(tr)
        self._obs_cache = {}
        self._st_cache = {}
        self._ctx_cache = {}
        self.obs = self._obs_at(1)

        # hubs touched by a visible no-fly zone: use a dock point outside the zone, or mark blocked
        self.hub_blocked = set()
        self.hub_dock = {}
        for h in self.hubs:
            touched = None
            for z in self.nfzs:
                dz = _hyp(h["x"] - z[0], h["y"] - z[1])
                if dz <= z[2] + DOCK_R + 2.0:
                    if touched is None or dz - z[2] < touched[0]:
                        touched = (dz - z[2], z, dz)
            if touched is None:
                continue
            z = touched[1]
            dz = touched[2]
            okp = None
            if dz > 1e-6:
                px = _clamp(h["x"] + (h["x"] - z[0]) / dz * 23.3, 0.5, MAP - 0.5)
                py = _clamp(h["y"] + (h["y"] - z[1]) / dz * 23.3, 0.5, MAP - 0.5)
                okp = (px, py)
                if _hyp(px - h["x"], py - h["y"]) > DOCK_R - 1.0:
                    okp = None
                else:
                    for z2 in self.nfzs:
                        if _hyp(px - z2[0], py - z2[1]) < z2[2] + 2.2:
                            okp = None
                            break
            if okp is not None:
                self.hub_dock[h["id"]] = okp
            else:
                self.hub_blocked.add(h["id"])

        # orders
        fresh = {}
        self.orders = {}
        self.avail = {h["id"]: [] for h in self.hubs}
        for o in state["orders"]:
            oid = o["id"]
            v = float(o["base_reward"]) * PW.get(o["priority"], 1.0)
            o["_v"] = v
            self.orders[oid] = o
            if oid not in self.seen:
                self.seen[oid] = 1
                self.sum_v += v
                oh = o.get("origin_hub_id") or o.get("hub_id")
                if oh in self.hub_arr:
                    fresh.setdefault(oh, []).append((float(o["weight"]), v, t))
            if o["status"] == "AVAILABLE" and o["hub_id"] in self.avail:
                self.avail[o["hub_id"]].append(o)

        for oh, lst in fresh.items():
            # several orders appearing at once is a recon reveal, not the hub's normal flow
            if len(lst) < 4:
                self.hub_arr[oh].extend(lst)
        # recon bookkeeping
        vis = set(str(z["id"]) for z in state.get("recon_zones", []) or [])
        for zid, z in self.recon.items():
            if zid in self.recon_done:
                continue
            if t >= int(z["active_tick"]) and zid not in vis:
                self.recon_done.add(zid)
            elif t > int(z["expire_tick"]):
                self.recon_done.add(zid)

    def _drift_at(self, t):
        c = self._drift_cache.get(t)
        if c is not None:
            return c
        best = None
        for k in self.wind_ticks:
            if k <= t:
                best = k
            else:
                break
        if best is None:
            best = self.wind_ticks[0]
        v = self.wind_known[best]
        c = (DRIFT * v[0], DRIFT * v[1])
        self._drift_cache[t] = c
        return c

    def _wind_raw(self, t):
        best = None
        for k in self.wind_ticks:
            if k <= t:
                best = k
            else:
                break
        if best is None:
            best = self.wind_ticks[0]
        return self.wind_known[best]

    def _storms_at(self, tau):
        """Storm circles (x, y, r_plan) predicted `tau` ticks ahead."""
        if tau < 0:
            tau = 0
        elif tau > 45:
            tau = 45
        c = self._st_cache.get(tau)
        if c is None:
            c = []
            for i, st in enumerate(self.storms):
                p = self.storm_traj[i][tau]
                c.append((p[0], p[1], st[3] + min(8.0, 0.4 * tau)))
            self._st_cache[tau] = c
        return c

    def _obs_at(self, tau):
        """Path obstacles (x, y, R, kind) for a leg flown about `tau` ticks from now."""
        b = int(tau) // 3
        c = self._obs_cache.get(b)
        if c is None:
            tq = b * 3 + 1
            c = []
            for st in self._storms_at(tq):
                c.append((st[0], st[1], st[2] + P["STORM_PAD"], 0, st[2] + 1.0))
            ta = self.tick + tq
            for z in self.nfzs:
                if z[3] <= ta + P["NFZ_LOOK"] and z[4] >= ta - 2:
                    c.append((z[0], z[1], z[2] + P["NFZ_PAD"], 1, z[2] + 2.0))
            # two hazards with no usable gap between them act as one bigger obstacle
            nb = len(c)
            for i in range(nb):
                for j in range(i + 1, nb):
                    a1 = c[i]
                    a2 = c[j]
                    dd = _hyp(a2[0] - a1[0], a2[1] - a1[1])
                    if dd >= a1[2] + a2[2] + 22.0 or dd < 1e-6:
                        continue
                    if dd + a2[2] <= a1[2] or dd + a1[2] <= a2[2]:
                        continue
                    rad = 0.5 * (dd + a1[2] + a2[2])
                    if rad > 270.0:
                        continue
                    f = (rad - a1[2]) / dd
                    c.append((a1[0] + (a2[0] - a1[0]) * f, a1[1] + (a2[1] - a1[1]) * f, rad, 2, rad))
            self._obs_cache[b] = c
        return c

    @staticmethod
    def _gs(s, ux, uy, w):
        a = w[0] * ux + w[1] * uy
        disc = s * s - (w[0] * w[0] + w[1] * w[1]) + a * a
        if disc <= 0.0:
            return max(2.0, s * 0.25)
        return max(2.0, a + math.sqrt(disc))

    # ---------------------------------------------------------------- paths
    def _path(self, x1, y1, x2, y2, obs=None, prefer=0.0):
        """Route from (x1,y1) to (x2,y2): (distance, wx, wy, storm_dist).

        storm_dist is the part of the route flown inside storm cores, which only happens
        when the start or the goal itself is inside a storm. A goal inside a storm is
        entered from the nearest edge instead of straight through the middle.
        """
        if obs is None:
            obs = self.obs
        if not obs:
            return _hyp(x2 - x1, y2 - y1), x2, y2, 0.0
        sx, sy = x1, y1
        gx, gy = x2, y2
        pre = 0.0
        post = 0.0
        e = 0.0
        first = None
        for ob in obs:
            if ob[3] != 0:
                continue
            core = ob[4]
            ds = _hyp(sx - ob[0], sy - ob[1])
            dg = _hyp(gx - ob[0], gy - ob[1])
            if ds <= core and dg <= core:
                e += _hyp(gx - sx, gy - sy)
                return e, x2, y2, e
            if ds <= core:
                # start inside: leave along the straight line unless the radial exit is much shorter
                ddx = gx - sx
                ddy = gy - sy
                ln = _hyp(ddx, ddy)
                ux = ddx / ln
                uy = ddy / ln
                fx = sx - ob[0]
                fy = sy - ob[1]
                bq = fx * ux + fy * uy
                disc = bq * bq - (fx * fx + fy * fy - core * core)
                chord = (-bq + math.sqrt(disc)) if disc > 0.0 else 0.0
                radial = core - ds + 2.0
                ex = sx
                ey = sy
                if ds > 1e-6:
                    ex = _clamp(ob[0] + fx / ds * (core + 2.0), 1.0, MAP - 1.0)
                    ey = _clamp(ob[1] + fy / ds * (core + 2.0), 1.0, MAP - 1.0)
                # the radial exit only counts if it really leaves the storm (not when the map edge cuts it off)
                if chord > 1.6 * radial + 25.0 and ds > 1e-6 and _hyp(ex - ob[0], ey - ob[1]) > core:
                    pre += _hyp(ex - sx, ey - sy)
                    e += _hyp(ex - sx, ey - sy)
                    if first is None and radial > 14.0:
                        first = (ex, ey)
                    sx, sy = ex, ey
                else:
                    e += min(chord, ln)
            elif dg <= core:
                # goal inside: compare flying straight in with entering at the edge nearest the goal
                ddx = sx - gx
                ddy = sy - gy
                ln = _hyp(ddx, ddy)
                ux = ddx / ln
                uy = ddy / ln
                fx = gx - ob[0]
                fy = gy - ob[1]
                bq = fx * ux + fy * uy
                disc = bq * bq - (fx * fx + fy * fy - core * core)
                chord = min(ln, (-bq + math.sqrt(disc)) if disc > 0.0 else 0.0)
                depth = core - dg
                if dg > 1e-6:
                    ex = _clamp(ob[0] + (gx - ob[0]) / dg * (ob[2] + 1.0), 1.0, MAP - 1.0)
                    ey = _clamp(ob[1] + (gy - ob[1]) / dg * (ob[2] + 1.0), 1.0, MAP - 1.0)
                else:
                    ex, ey = gx, gy
                if (dg > 1e-6 and chord > depth + 25.0 and _hyp(ex - sx, ey - sy) > 45.0
                        and _hyp(ex - ob[0], ey - ob[1]) > core):
                    post += _hyp(gx - ex, gy - ey)
                    e += depth
                    gx, gy = ex, ey
                else:
                    e += chord
        dist, wx, wy = self._path_core(sx, sy, gx, gy, obs, prefer)
        if first is not None:
            wx, wy = first
        elif (gx != x2 or gy != y2) and wx == gx and wy == gy and dist < 3.0:
            wx, wy = x2, y2
        return pre + dist + post, wx, wy, e

    def _path_core(self, x1, y1, x2, y2, obs, prefer=0.0):
        """Return (distance, wx, wy): route length and first waypoint, detouring obstacles.

        Each obstacle is (cx, cy, padded_radius, kind, core_radius). An endpoint inside the
        core cannot be avoided; an endpoint inside the padding only shrinks the padding.
        """
        dx = x2 - x1
        dy = y2 - y1
        l2 = dx * dx + dy * dy
        if l2 < 1e-9:
            return 0.0, x2, y2
        ln = math.sqrt(l2)
        if not obs:
            return ln, x2, y2
        best_t = 2.0
        hit = None
        for ob in obs:
            cx = ob[0]
            cy = ob[1]
            ax = cx - x1
            ay = cy - y1
            tt = (ax * dx + ay * dy) / l2
            if tt <= 0.0 or tt >= 1.0:
                continue
            px = x1 + tt * dx - cx
            py = y1 + tt * dy - cy
            pd2 = px * px + py * py
            rad = ob[2]
            if pd2 >= rad * rad:
                continue
            core = ob[4]
            d1 = math.sqrt(ax * ax + ay * ay)
            if d1 <= core:
                continue
            d2 = _hyp(cx - x2, cy - y2)
            if d2 <= core:
                continue
            reff = min(rad, d1 - 0.5, d2 - 0.5)
            if reff < core:
                reff = core
            if pd2 < reff * reff and tt < best_t:
                best_t = tt
                hit = (cx, cy, reff, d1, d2, ob)
        if hit is None:
            return ln, x2, y2
        cx, cy, rad, d1, d2, hob = hit
        if d1 <= rad:
            d1 = rad + 1e-3
        if d2 <= rad:
            d2 = rad + 1e-3
        l1 = math.sqrt(max(0.0, d1 * d1 - rad * rad))
        lq = math.sqrt(max(0.0, d2 * d2 - rad * rad))
        a0 = math.atan2(cy - y1, cx - x1)
        th = math.asin(min(1.0, rad / d1))
        cosphi = ((x1 - cx) * (x2 - cx) + (y1 - cy) * (y2 - cy)) / (d1 * d2)
        phi = math.acos(_clamp(cosphi, -1.0, 1.0))
        g1 = math.acos(min(1.0, rad / d1))
        g2 = math.acos(min(1.0, rad / d2))
        # which side is the short way round: the one whose tangent heading is closer to the goal
        cross = (cx - x1) * dy - (cy - y1) * dx
        short_sg = 1.0 if cross < 0.0 else -1.0
        best = None
        for sg in (1.0, -1.0):
            ang = a0 - sg * th
            tdx = math.cos(ang)
            tdy = math.sin(ang)
            if sg == short_sg:
                arc = max(0.0, phi - g1 - g2)
            else:
                arc = max(0.0, 2.0 * math.pi - phi - g1 - g2)
            dtot = l1 + lq + rad * arc
            reach = max(l1 * 1.12, 30.0)
            wxp = x1 + tdx * reach
            wyp = y1 + tdy * reach
            if wxp < 1.0 or wxp > MAP - 1.0 or wyp < 1.0 or wyp > MAP - 1.0:
                dtot += 250.0
                wxp = _clamp(wxp, 1.0, MAP - 1.0)
                wyp = _clamp(wyp, 1.0, MAP - 1.0)
            for ob2 in obs:
                if ob2 is hob or ob2[3] == 2:
                    continue
                c2x, c2y, r2 = ob2[0], ob2[1], ob2[4]
                if _hyp(c2x - x1, c2y - y1) <= r2:
                    continue
                if _seg_hits(x1, y1, wxp, wyp, c2x, c2y, r2):
                    dtot += 80.0
            if prefer != 0.0 and sg != prefer:
                dtot += 45.0
            cand = (dtot, -sg, wxp, wyp)
            if best is None or cand < best:
                best = cand
        self._last_sg = -best[1]
        return best[0], best[2], best[3]

    def _geo(self, x1, y1, x2, y2, s, t0, stop_r):
        """Geometry of a leg: (distance, storm_distance, ux, uy) or None when already there."""
        dx = x2 - x1
        dy = y2 - y1
        ln = _hyp(dx, dy)
        if ln - stop_r <= 0.0 or ln < 1e-9:
            return None
        tau = (t0 - self.tick) + 0.5 * ln / s
        dist, _, _, e = self._path(x1, y1, x2, y2, self._obs_at(tau))
        d = dist - stop_r
        if d <= 0.0:
            return None
        if e > d:
            e = d
        return d, e, dx / ln, dy / ln

    def _legn(self, geo, s, t0):
        """Ticks for a leg geometry flown from tick t0: (ticks, distance, storm_ticks)."""
        if geo is None:
            return 0, 0.0, 0
        d, e, ux, uy = geo
        w0 = self._drift_at(t0)
        g = self._gs(s, ux, uy, w0)
        k = 0
        if e > 0.0:
            k = int(math.ceil(e / self._gs(s * STORM_SPEED, ux, uy, w0))) + 1
        n = int(math.ceil((d - e) / g - 1e-9)) + k
        w1 = self._drift_at(t0 + n)
        if w1 != w0:
            g1 = self._gs(s, ux, uy, w1)
            if g1 < g:
                if e > 0.0:
                    k = int(math.ceil(e / self._gs(s * STORM_SPEED, ux, uy, w1))) + 1
                n = int(math.ceil((d - e) / g1 - 1e-9)) + k
        return n, d, k

    def _leg(self, x1, y1, x2, y2, s, t0, stop_r):
        """Estimate a flight leg: (ticks, distance, storm_ticks)."""
        return self._legn(self._geo(x1, y1, x2, y2, s, t0, stop_r), s, t0)

    @staticmethod
    def _leg_drain(leg, base, pay, s):
        n, d, k = leg
        pt = base + WEIGHT_K * pay
        return n * pt + DIST_K * d + 1.4 * k * (pt + DIST_K * s * STORM_SPEED)

    def _hub_pen(self, hub, s, base):
        """Extra battery to dock at a hub that sits inside a no-fly zone (slow, +6 drain per tick)."""
        if hub["id"] not in self.hub_blocked:
            return 0.0
        worst = 0.0
        for z in self.nfzs:
            dz = _hyp(hub["x"] - z[0], hub["y"] - z[1])
            depth = z[2] + 2.0 - (dz + DOCK_R - 3.0)
            if dz <= z[2] + DOCK_R + 2.0 and depth > 0.0:
                ticks = math.ceil(depth / max(4.0, NFZ_SPEED * s - 6.0)) + 1
                worst = max(worst, ticks * (NFZ_DRAIN + 1.5 * base + 1.0) + 8.0)
        return max(worst, 14.0)

    def _ret_need(self, x, y, pay, d, t):
        """Cheapest battery to reach a hub from (x, y). Returns (need, hub, ticks)."""
        s = d["max_speed"]
        base = self.specs[d["drone_class"]]["base_drain"]
        best = None
        for h in self.hubs:
            lg = self._leg(x, y, h["x"], h["y"], s, t, DOCK_R - 3.0)
            c = self._leg_drain(lg, base, pay, s) + self._hub_pen(h, s, base)
            # storms close to the hub or the drone can move or surge onto the route: pad the estimate
            tau = min(45, lg[0])
            for st in self._storms_at(tau):
                if (_hyp(h["x"] - st[0], h["y"] - st[1]) <= st[2] + P["STORM_NEAR"]
                        or _seg_hits(x, y, h["x"], h["y"], st[0], st[1], st[2] + P["STORM_NEAR"])):
                    c = c * P["STORM_F"] + 1.5
                    break
            if best is None or c < best[0]:
                best = (c, h, lg[0])
        return best

    def _hover_need(self, t):
        return (self.max_ticks - t) * HOVER * STORM_MULT + 1.0

    # ------------------------------------------------------------- movement
    def _ctx(self, k):
        """World predicted k ticks ahead: (storms, drift_x, drift_y, nfz_active, nfz_hard, tick)."""
        c = self._ctx_cache.get(k)
        if c is not None:
            return c
        t = self.tick + k
        if k == 0:
            storms = [(st[0], st[1], st[2]) for st in self.storms]
        else:
            kk = min(k, 45)
            storms = []
            for i, st in enumerate(self.storms):
                pq = self.storm_traj[i][kk]
                storms.append((pq[0], pq[1], max(st[2], st[3]) + min(6.0, 0.3 * k)))
        wv = self._wind_raw(t)
        act = [z for z in self.nfzs if z[3] <= t <= z[4]]
        hard = [z for z in self.nfzs if z[3] <= t + 1 and z[4] >= t]
        c = (storms, DRIFT * wv[0], DRIFT * wv[1], act, hard, t)
        self._ctx_cache[k] = c
        return c

    def _predict(self, d, ax, ay, ctx=None):
        """Replicate the engine's MOVE. Returns (nx, ny, drain, nfz_hit)."""
        if ctx is None:
            ctx = self._ctx(0)
        storms = ctx[0]
        x = d["x"]
        y = d["y"]
        in_st = False
        for st in storms:
            if _hyp(x - st[0], y - st[1]) <= st[2]:
                in_st = True
                break
        in_nz = False
        for z in ctx[3]:
            if _hyp(x - z[0], y - z[1]) <= z[2]:
                in_nz = True
                break
        sp = d["max_speed"] * (STORM_SPEED if in_st else 1.0) * (NFZ_SPEED if in_nz else 1.0)
        dx = ax - x
        dy = ay - y
        dd = _hyp(dx, dy)
        if dd > 1e-6:
            step = min(dd, sp)
            mx = dx / dd * step + ctx[1]
            my = dy / dd * step + ctx[2]
        else:
            mx = ctx[1]
            my = ctx[2]
        nx = _clamp(x + mx, 0.0, MAP)
        ny = _clamp(y + my, 0.0, MAP)
        ad = _hyp(nx - x, ny - y)
        st_hit = False
        for st in storms:
            if _seg_hits(x, y, nx, ny, st[0], st[1], st[2] + 0.05):
                st_hit = True
                break
        base = self.specs[d["drone_class"]]["base_drain"]
        drain = (base + DIST_K * ad + WEIGHT_K * d["payload_weight"]) * (STORM_MULT if st_hit else 1.0)
        nz_hit = False
        for z in ctx[4]:
            if _seg_hits(x, y, nx, ny, z[0], z[1], z[2] + 1.5):
                nz_hit = True
                break
        if nz_hit:
            drain += NFZ_DRAIN
        return nx, ny, drain, nz_hit

    def _speed_now(self, d, ctx):
        x = d["x"]
        y = d["y"]
        sp = d["max_speed"]
        for st in ctx[0]:
            if _hyp(x - st[0], y - st[1]) <= st[2]:
                sp *= STORM_SPEED
                break
        for z in ctx[3]:
            if _hyp(x - z[0], y - z[1]) <= z[2]:
                sp *= NFZ_SPEED
                break
        return sp

    def _aim(self, d, gx, gy, sp, ctx):
        """Aim point so that, after wind drift, the drone tracks the line to (gx, gy)."""
        x = d["x"]
        y = d["y"]
        wx = ctx[1]
        wy = ctx[2]
        tx = gx - wx
        ty = gy - wy
        if _hyp(tx - x, ty - y) <= sp:
            ax, ay = tx, ty
        else:
            ddx = gx - x
            ddy = gy - y
            ln = _hyp(ddx, ddy)
            ux = ddx / ln
            uy = ddy / ln
            a = wx * ux + wy * uy
            disc = sp * sp - (wx * wx + wy * wy) + a * a
            if disc <= 0.0:
                ax, ay = tx, ty
            else:
                g = a + math.sqrt(disc)
                if g <= 0.5:
                    ax, ay = tx, ty
                else:
                    ax = x + g * ux - wx
                    ay = y + g * uy - wy
        return _clamp(ax, 0.0, MAP), _clamp(ay, 0.0, MAP)

    def _inside_hard(self, x, y, ctx=None):
        if ctx is None:
            ctx = self._ctx(0)
        for z in ctx[4]:
            if _hyp(x - z[0], y - z[1]) <= z[2] + 1.5:
                return z
        return None

    def _step_toward(self, d, tx, ty, stop_r, allow=False, k=0):
        """One navigation step toward (tx, ty), k ticks from now. Returns (ax, ay, nx, ny, drain, nz)."""
        ctx = self._ctx(k)
        tk = ctx[5]
        x = d["x"]
        y = d["y"]
        sp = self._speed_now(d, ctx)
        zin = self._inside_hard(x, y, ctx)
        if zin is not None and allow and _hyp(tx - zin[0], ty - zin[1]) <= zin[2] + 1.5:
            zin = None
        if zin is not None:
            # already inside a live no-fly zone: leave by the shortest way
            ddx = x - zin[0]
            ddy = y - zin[1]
            ln = _hyp(ddx, ddy)
            if ln < 1e-6:
                ddx, ddy, ln = tx - x, ty - y, max(1e-6, _hyp(tx - x, ty - y))
            gx = _clamp(x + ddx / ln * (sp + 5.0), 0.0, MAP)
            gy = _clamp(y + ddy / ln * (sp + 5.0), 0.0, MAP)
            ax, ay = self._aim(d, gx, gy, sp, ctx)
            nx, ny, drain, nz = self._predict(d, ax, ay, ctx)
            return ax, ay, nx, ny, drain, nz
        did = d["id"]
        cw = self.wp.get(did)
        wpx = None
        if cw is not None:
            if cw[3] == (tx, ty) and tk <= cw[2] and _hyp(cw[0] - x, cw[1] - y) > 14.0:
                wpx, wpy = cw[0], cw[1]
                direct = False
            else:
                self.wp.pop(did, None)
        if wpx is None:
            dist, wpx, wpy, _e = self._path(x, y, tx, ty, self._obs_at(k + 2), self.side.get(did, 0.0))
            direct = (wpx == tx and wpy == ty)
            if direct:
                self.side.pop(did, None)
            else:
                self.side[did] = self._last_sg
                self.wp[did] = (wpx, wpy, tk + 4, (tx, ty))
        if direct:
            ln = _hyp(tx - x, ty - y)
            go = max(0.0, ln - stop_r)
            if ln > 1e-6:
                gx = x + (tx - x) / ln * go
                gy = y + (ty - y) / ln * go
            else:
                gx, gy = x, y
        else:
            gx, gy = wpx, wpy
        ax, ay = self._aim(d, gx, gy, sp, ctx)
        nx, ny, drain, nz = self._predict(d, ax, ay, ctx)
        if allow:
            return ax, ay, nx, ny, drain, nz
        if not nz:
            # inside an announced zone: make sure we are out before it goes live
            for z in self.nfzs:
                if z[3] <= tk + 1:
                    continue
                dzc = _hyp(x - z[0], y - z[1])
                rr = z[2] + 2.0
                if dzc > rr:
                    continue
                if _hyp(tx - z[0], ty - z[1]) <= rr:
                    continue
                stepd = max(1.0, _hyp(nx - x, ny - y))
                hx = (nx - x) / stepd
                hy = (ny - y) / stepd
                fx = x - z[0]
                fy = y - z[1]
                bq = fx * hx + fy * hy
                disc = bq * bq - (fx * fx + fy * fy - rr * rr)
                chord = (-bq + math.sqrt(disc)) if disc > 0.0 else 0.0
                left = z[3] - tk - 1
                if chord / stepd > left and dzc > 1e-6:
                    ex = _clamp(x + fx / dzc * (rr - dzc + sp), 0.0, MAP)
                    ey = _clamp(y + fy / dzc * (rr - dzc + sp), 0.0, MAP)
                    a2x, a2y = self._aim(d, ex, ey, sp, ctx)
                    n2x, n2y, dr2, nz2 = self._predict(d, a2x, a2y, ctx)
                    if not nz2:
                        return a2x, a2y, n2x, n2y, dr2, nz2
            return ax, ay, nx, ny, drain, nz
        # reactive guard: rotate the ground heading until the step is clear of live NFZs
        ddx = gx - x
        ddy = gy - y
        ln = _hyp(ddx, ddy)
        if ln < 1e-6:
            ddx, ddy, ln = tx - x, ty - y, max(1e-6, _hyp(tx - x, ty - y))
        ux = ddx / ln
        uy = ddy / ln
        for ang in (25, -25, 50, -50, 75, -75, 100, -100, 130, -130, 160, -160):
            ca = math.cos(math.radians(ang))
            sa = math.sin(math.radians(ang))
            rx = ux * ca - uy * sa
            ry = ux * sa + uy * ca
            g2x = _clamp(x + rx * sp * 1.2, 0.0, MAP)
            g2y = _clamp(y + ry * sp * 1.2, 0.0, MAP)
            a2x, a2y = self._aim(d, g2x, g2y, sp, ctx)
            n2x, n2y, dr2, nz2 = self._predict(d, a2x, a2y, ctx)
            if not nz2:
                return a2x, a2y, n2x, n2y, dr2, nz2
        return ax, ay, nx, ny, drain, nz

    # ------------------------------------------------------- forward simulation
    def _hub_target(self, hub):
        dp = self.hub_dock.get(hub["id"])
        if dp is not None:
            return dp[0], dp[1], 0.6, False
        return hub["x"], hub["y"], DOCK_R - 3.0, hub["id"] in self.hub_blocked

    def _sim_to(self, d, x, y, bat, pay, tx, ty, stop_r, k0, allow=False, limit=42):
        """Fly the real navigator forward in the predicted world. Returns (used, ticks, ok, x, y)."""
        sd = {"id": "~sim", "x": x, "y": y, "max_speed": d["max_speed"],
              "drone_class": d["drone_class"], "payload_weight": pay}
        sg = self.side.get(d["id"])
        if sg is not None:
            self.side["~sim"] = sg
        else:
            self.side.pop("~sim", None)
        cw = self.wp.get(d["id"])
        if cw is not None and k0 == 0:
            self.wp["~sim"] = cw
        else:
            self.wp.pop("~sim", None)
        used = 0.0
        k = k0
        for _ in range(limit):
            if _hyp(tx - sd["x"], ty - sd["y"]) <= stop_r + 0.05:
                return used, k - k0, True, sd["x"], sd["y"]
            ax, ay, nx, ny, drain, nz = self._step_toward(sd, tx, ty, stop_r, allow, min(k, 44))
            used += drain
            if used > bat + 1e-9:
                return used, k - k0 + 1, False, nx, ny
            sd["x"] = nx
            sd["y"] = ny
            k += 1
        ok = _hyp(tx - sd["x"], ty - sd["y"]) <= stop_r + 0.05
        return used, k - k0, ok, sd["x"], sd["y"]

    def _sim_home(self, d, x, y, bat, pay, k0, nbest=2):
        """Simulate the flight to the most promising hubs. Returns ((used, hub, ticks) or None, est_hub)."""
        s = d["max_speed"]
        base = self.specs[d["drone_class"]]["base_drain"]
        cands = []
        for h in self.hubs:
            lg = self._leg(x, y, h["x"], h["y"], s, self.tick + k0, DOCK_R - 3.0)
            cands.append((self._leg_drain(lg, base, pay, s) + self._hub_pen(h, s, base), h["id"], h))
        cands.sort(key=lambda z: (z[0], z[1]))
        best = None
        for (c, _hid, h) in cands[:nbest]:
            tx, ty, sr, al = self._hub_target(h)
            used, n, ok, _ex, _ey = self._sim_to(d, x, y, bat, pay, tx, ty, sr, k0, al)
            if ok and (best is None or used < best[0]):
                best = (used, h, n)
        return best, cands[0][2]

    def _sim_tour(self, d, orders):
        """True if the simulated tour (drops in order, then home) fits the battery with margin."""
        x = d["x"]
        y = d["y"]
        bat = d["battery"]
        pay = d["payload_weight"]
        for o in orders:
            pay += o["weight"]
        used = 0.0
        k = 1
        for o in orders:
            u, n, ok, x, y = self._sim_to(d, x, y, bat - used, pay, o["x"], o["y"], DROP_R - 2.5, k)
            if not ok:
                return False
            k += n
            dl = 0.3
            for st in self._ctx(min(k, 44))[0]:
                if _hyp(x - st[0], y - st[1]) <= st[2]:
                    dl *= STORM_MULT
                    break
            used += u + dl
            k += 1
            pay = max(0.0, pay - o["weight"])
        home, _h = self._sim_home(d, x, y, bat - used, pay, k)
        if home is None:
            return bat - used >= self._hover_need(self.tick + k)
        return (used + home[0]) * P["SM1"] + P["SM0"] <= bat

    def _zone_at(self, x, y):
        """(live, pending): no-fly zones containing (x, y) that are live now / only announced."""
        live = None
        pend = None
        t = self.tick
        for z in self.nfzs:
            if _hyp(x - z[0], y - z[1]) <= z[2] + 1.6:
                if z[3] <= t + 1:
                    live = z
                elif pend is None or z[3] < pend[3]:
                    pend = z
        return live, pend

    def _can_hover_out(self, d):
        """True if the drone can simply hover until the last tick (and is clear of no-fly zones)."""
        if d["battery"] < self._hover_need(self.tick):
            return False
        for z in self.nfzs:
            if _hyp(d["x"] - z[0], d["y"] - z[1]) <= z[2] + 6.0:
                return False
        return True

    def _to_hub(self, d, hub, label):
        if P["SIM"] and self._hub_at(d) is None and self._can_hover_out(d):
            txh, tyh, srh, alh = self._hub_target(hub)
            u0, n0, ok0, _ex, _ey = self._sim_to(d, d["x"], d["y"], d["battery"], d["payload_weight"],
                                                 txh, tyh, srh, 0, alh)
            if (not ok0) or u0 > d["battery"] - 0.3 or self.tick + n0 >= self.max_ticks:
                # the hub is out of reach or the game ends first: hovering is the safe, cheap choice
                return {"type": "IDLE", "drone_id": d["id"], "debug_label": "hover_end"}
        dp = self.hub_dock.get(hub["id"])
        if dp is not None:
            if _hyp(dp[0] - d["x"], dp[1] - d["y"]) <= 1.2:
                return {"type": "IDLE", "drone_id": d["id"], "debug_label": "arrived"}
            return self._move(d, dp[0], dp[1], 0.6, label, True)
        return self._move(d, hub["x"], hub["y"], DOCK_R - 3.0, label, True, hub["id"] in self.hub_blocked)

    def _move(self, d, tx, ty, stop_r, label, to_hub=False, allow=False):
        """Safe MOVE action toward a target; diverts to a hub if battery would be at risk."""
        t = self.tick
        if _hyp(tx - d["x"], ty - d["y"]) <= stop_r + 0.05:
            # already there: never burn battery on a zero-length move
            return {"type": "IDLE", "drone_id": d["id"], "debug_label": "arrived"}
        ax, ay, nx, ny, drain, nz = self._step_toward(d, tx, ty, stop_r, allow)
        b_after = d["battery"] - drain
        if not to_hub:
            pay = d["payload_weight"]
            need, hub, _ = self._ret_need(nx, ny, pay, d, t + 1)
            ok = b_after >= need * P["F1"] + P["F0"]
            if ok and P["SIM"] and b_after < need * P["SIM_TRIG"] + 8.0:
                # thin margin: fly the way home in simulation before committing to this step
                home, _h = self._sim_home(d, nx, ny, b_after, pay, 1)
                ok = home is not None and b_after >= home[0] * P["SF1"] + P["SF0"]
            if not ok and b_after >= self._hover_need(t + 1):
                ok = True
            if not ok:
                hub0 = None
                if P["SIM"]:
                    home, h_est = self._sim_home(d, d["x"], d["y"], d["battery"], pay, 0, 3)
                    hub0 = home[1] if home is not None else h_est
                else:
                    need0, hub0, _ = self._ret_need(d["x"], d["y"], pay, d, t)
                pl = self.plan.get(d["id"])
                if pl is None:
                    pl = {}
                    self.plan[d["id"]] = pl
                pl["rtb"] = hub0["id"]
                return self._to_hub(d, hub0, "rtb_low")
        elif b_after < 0.0:
            # cannot afford this step: hover if that is survivable
            if d["battery"] > HOVER * STORM_MULT + 0.2:
                return {"type": "IDLE", "drone_id": d["id"], "debug_label": "hold"}
        return {"type": "MOVE", "drone_id": d["id"], "x": float(ax), "y": float(ay), "debug_label": label[:32]}

    # ------------------------------------------------------------- valuation
    def _val(self, o, td, tload):
        v = o["_v"]
        if o["perishable"] and o["decay_rate"] > 0.0:
            fl = o["first_loaded_tick"]
            if fl is None:
                fl = tload
            v *= max(0.35, 1.0 - o["decay_rate"] * max(0, td - fl))
        dl = o["deadline_tick"]
        if td <= dl:
            if o["priority"] != "STANDARD":
                return v * (1.0 + P["EARLY"] * (dl - td) / max(1, dl - o["spawn_tick"]))
            return v
        if td <= o["expire_tick"]:
            return v * P["LATE"]
        return -1.0

    def _drop_blocked(self, o, td):
        """True if the drop point sits in a no-fly zone that is live around tick td."""
        for z in self.nfzs:
            if _hyp(o["x"] - z[0], o["y"] - z[1]) <= z[2] + DROP_R + 3.0:
                if z[3] - 2 <= td <= z[4] + 1:
                    return True
        return False

    def _od(self, o, hub):
        key = (o["id"], hub["id"])
        c = self.dcache.get(key)
        if c is None:
            dh = _hyp(o["x"] - hub["x"], o["y"] - hub["y"])
            dr = min(_hyp(o["x"] - h["x"], o["y"] - h["y"]) for h in self.hubs)
            c = (dh, dr)
            self.dcache[key] = c
        return c

    def _end_wait(self, hub_id, t_arr, left_frac):
        """Expected ticks lost at a landing hub before the drone can fly again (no power / pad queue)."""
        if left_frac >= 0.6 or P["ENDW"] <= 0.0:
            return 0.0
        w = 0.0
        for b in self.blackouts.values():
            if b[0] == hub_id and b[1] - 4 <= t_arr <= b[2]:
                w = max(w, b[2] + 1.0 - t_arr)
        hs = self.hub_by_id.get(hub_id) or {}
        pads = max(1, int(hs.get("charge_pads", 1)))
        q = self.padq.get(hub_id, 0)
        w += max(0, q - pads + 1) * 4.0 / pads
        return w * P["ENDW"] * (1.0 if left_frac < 0.4 else 0.5)

    def _charge_wait(self, hub_id, deficit):
        """Ticks until `deficit` battery can be charged at this hub, honouring blackouts."""
        t = self.tick
        n = int(math.ceil(deficit / CHARGE_RATE))
        wins = sorted((b[1], b[2]) for b in self.blackouts.values() if b[0] == hub_id and b[2] >= t)
        cur = t
        left = n
        for (s0, e0) in wins:
            if s0 <= cur:
                cur = max(cur, e0 + 1)
                continue
            if cur + left <= s0:
                break
            left -= (s0 - cur)
            cur = e0 + 1
        return (cur + left) - t

    # ---------------------------------------------------------- trip planner
    def _best_trip(self, d, hub, claimed):
        t = self.tick
        s = d["max_speed"]
        spec = self.specs[d["drone_class"]]
        base = spec["base_drain"]
        b = d["battery"]
        maxb = d["max_battery"]
        cap = d["max_payload"]
        x0 = d["x"]
        y0 = d["y"]
        if self._zone_at(x0, y0)[0] is not None:
            return None
        scored = []
        pool = self.avail.get(hub["id"], ())
        ho = self.handoff.get(hub["id"])
        if ho:
            mine = self.didx.get(d["id"], -1)
            extra = [o for (ui, o) in ho if ui < mine]
            if extra:
                pool = list(pool) + extra
        for o in pool:
            if o["id"] in claimed or o["weight"] > cap + 1e-9:
                continue
            dh, dr = self._od(o, hub)
            n1 = dh / s
            td = t + 1 + int(math.ceil(n1))
            if td > o["expire_tick"]:
                continue
            if self._drop_blocked(o, td):
                continue
            val = self._val(o, td, t)
            if val <= 0.0:
                continue
            scored.append((-(val / (n1 + dr / s + 3.0)), o["id"], o))
        if not scored:
            return None
        scored.sort(key=lambda z: (z[0], z[1]))
        top = [z[2] for z in scored[:P["NTOP"]]]
        n = len(top)
        # leg matrices
        stop = DROP_R - 2.5
        m0 = [self._geo(x0, y0, o["x"], o["y"], s, t + 1, stop) for o in top]
        mm = [[0] * n for _ in range(n)]
        ret = []
        for i in range(n):
            oi = top[i]
            row = []
            for h in self.hubs:
                gq = self._geo(oi["x"], oi["y"], h["x"], h["y"], s, t + 8, DOCK_R - 12.0)
                row.append((gq, h["id"], self._hub_pen(h, s, base)))
            ret.append(row)
        wts = [o["weight"] for o in top]
        below = self.caps_below.get(d["drone_class"], [])
        fit = []
        for o in top:
            smaller = 0
            for c in below:
                if o["weight"] <= c + 1e-9:
                    smaller += 1
            fit.append(1.0 if smaller == 0 else (P["FIT1"] if smaller == 1 else P["FIT2"]))
        in_storm = []
        for o in top:
            f = False
            for st in self.storms:
                if _hyp(o["x"] - st[0], o["y"] - st[1]) <= st[3] + 4.0:
                    f = True
                    break
            in_storm.append(f)
        max_end = self.max_ticks - 1

        def sim(seq, t_dep, b_dep):
            tt = t_dep
            pay = 0.0
            for i in seq:
                pay += wts[i]
            used = 0.0
            gain = 0.0
            prev = -1
            for i in seq:
                if prev < 0:
                    gq = m0[i]
                else:
                    gq = mm[prev][i]
                    if gq == 0:
                        a = top[prev]
                        c = top[i]
                        gq = self._geo(a["x"], a["y"], c["x"], c["y"], s, t + 6, 8.0)
                        mm[prev][i] = gq
                lg = self._legn(gq, s, tt)
                used += self._leg_drain(lg, base, pay, s)
                tt += lg[0]
                o = top[i]
                if tt > o["expire_tick"] or tt > max_end:
                    return None
                if self._drop_blocked(o, tt):
                    return None
                g = self._val(o, tt, t_dep - 1)
                if g <= 0.0:
                    return None
                gain += g * fit[i]
                used += 0.3 * (STORM_MULT if in_storm[i] else 1.0)
                tt += 1
                pay -= wts[i]
                prev = i
            rc = None
            rn = 0
            rh = None
            bt_time = None
            for (gq, hid, pen) in ret[prev]:
                lg = self._legn(gq, s, tt)
                c = self._leg_drain(lg, base, 0.0, s) + pen
                if rc is None or c < rc:
                    rc = c
                    rn = lg[0]
                    rh = hid
                if (used + c) * P["M1"] + P["M0"] <= b_dep:
                    wq = self._end_wait(hid, tt + lg[0], (b_dep - used - c) / maxb)
                    tc = lg[0] + wq + back.get(hid, 0.0)
                    if bt_time is None or tc < bt_time[0]:
                        bt_time = (tc, c, lg[0], hid, wq)
            hov = (self.max_ticks - tt) * HOVER * STORM_MULT + 1.0
            if hov < rc:
                return gain, tt, used, used + hov, used, 0.0
            if bt_time is not None:
                return (gain, tt + bt_time[2] + bt_time[4], used, used + bt_time[1], used + bt_time[1],
                        back.get(bt_time[3], 0.0))
            wq = self._end_wait(rh, tt + rn, (min(maxb, b_dep) - used - rc) / maxb)
            return gain, tt + rn + wq, used, used + rc, used + rc, back.get(rh, 0.0)

        # cost of flying back from each possible landing hub to this (busier) loading hub
        back = {}
        r_here = self._rate(hub["id"], cap)
        for h in self.hubs:
            if h["id"] == hub["id"]:
                continue
            r_there = self._rate(h["id"], cap)
            f = 1.0 - (r_there / r_here if r_here > 1e-9 else 1.0)
            if f > 0.0:
                back[h["id"]] = P["RETK"] * f * _hyp(h["x"] - hub["x"], h["y"] - hub["y"]) / s
        lam = self._lam()
        best = None
        maxbatch = P["MAXB"]

        def consider(seq):
            nonlocal best
            r = sim(seq, t + 1, b)
            if r is None:
                return
            need_m = r[3] * P["M1"] + P["M0"]
            wait = 0
            if need_m > b:
                if need_m > maxb:
                    return
                wait = self._charge_wait(hub["id"], need_m - b)
                r = sim(seq, t + 1 + wait, need_m)
                if r is None:
                    return
            gain, t_end, used, need, spent, bk = r
            dur = (t_end - t) + P["CH"] * spent / CHARGE_RATE + bk
            util = gain - lam * dur
            cand = (util, -wait, tuple(top[i]["id"] for i in seq))
            if best is None or cand > best[0]:
                best = (cand, wait, [top[i] for i in seq], gain, need, seq)
                return True
            return False

        for i in range(n):
            consider((i,))
        if maxbatch >= 2:
            lim = min(n, P["NPAIR"])
            for i, j in combinations(range(lim), 2):
                if wts[i] + wts[j] > cap + 1e-9:
                    continue
                consider((i, j))
                consider((j, i))
        if maxbatch >= 3:
            lim = min(n, P["NTRI"])
            for comb in combinations(range(lim), 3):
                if wts[comb[0]] + wts[comb[1]] + wts[comb[2]] > cap + 1e-9:
                    continue
                for seq in permutations(comb):
                    consider(seq)
        if best is None:
            return None
        # greedy extension: keep inserting the order that improves the trip most
        while len(best[5]) < P["MAXB2"]:
            cur = best[5]
            wsum = 0.0
            for i in cur:
                wsum += wts[i]
            improved = False
            for j in range(n):
                if j in cur or wsum + wts[j] > cap + 1e-9:
                    continue
                for pos in range(len(cur) + 1):
                    if consider(cur[:pos] + (j,) + cur[pos:]):
                        improved = True
            if not improved:
                break
        return {"util": best[0][0], "wait": best[1], "orders": best[2], "gain": best[3], "need": best[4]}

    def _rate(self, hub_id, cap):
        """Recent value arrival (per tick) at a hub for orders this payload class can carry."""
        t = self.tick
        win = P["RWIN"]
        rv = 0.0
        for (w, v, ts) in self.hub_arr.get(hub_id, ()):
            if w <= cap + 1e-9 and ts > t - win:
                rv += v
        return rv / max(20.0, min(win, t + 1.0))

    def _lam(self):
        avg_v = self.sum_v / len(self.seen) if self.seen else 300.0
        return P["LAM"] * avg_v / 20.0

    # ----------------------------------------------------------- relay planner
    def _lm_speed(self, w):
        """Speed of the fastest class in the fleet able to carry weight w (for last-mile estimates)."""
        best = 0.0
        for c in self.fleet_classes:
            sp = self.specs[c]
            if sp["max_payload"] + 1e-9 >= w and sp["max_speed"] > best:
                best = sp["max_speed"]
        return best

    def _best_trunk(self, d, hub, claimed):
        """Best hub-to-hub relay haul for a docked drone, in the same shape as _best_trip."""
        if not P["RELAY"] or len(self.hubs) < 2 or self._zone_at(d["x"], d["y"])[0] is not None:
            return None
        t = self.tick
        s = d["max_speed"]
        base = self.specs[d["drone_class"]]["base_drain"]
        b = d["battery"]
        maxb = d["max_battery"]
        cap = d["max_payload"]
        lam = self._lam()
        pool = [o for o in self.avail.get(hub["id"], ()) if o["id"] not in claimed and o["weight"] <= cap + 1e-9]
        if not pool:
            return None
        r_here = self._rate(hub["id"], cap)
        best = None
        for hb in self.hubs:
            if hb["id"] == hub["id"] or hb["id"] in self.hub_blocked:
                continue
            cands = []
            for o in pool:
                da = _hyp(o["x"] - hub["x"], o["y"] - hub["y"])
                db = _hyp(o["x"] - hb["x"], o["y"] - hb["y"])
                if da - db < P["RELAY_MIN"] or db > 0.6 * da:
                    continue
                ls = self._lm_speed(o["weight"])
                if ls <= 0.0:
                    continue
                cands.append((o, db / ls + 2.0))
            if not cands:
                continue
            gq = self._geo(d["x"], d["y"], hb["x"], hb["y"], s, t + 1, DOCK_R - 3.0)

            def evaluate(t_dep, chosen_w):
                lg = self._legn(gq, s, t_dep)
                t_b = t_dep + lg[0]
                out = []
                for (o, nl) in cands:
                    t_del = int(t_b + 1 + P["RELAY_WAIT"] + nl)
                    if t_del > o["expire_tick"] or t_del >= self.max_ticks or self._drop_blocked(o, t_del):
                        continue
                    g = self._val(o, t_del, t_dep - 1)
                    if g <= 0.0:
                        continue
                    g = g * P["RELAY_F"] - P["RELAY_LMK"] * lam * (2.0 * nl + 2.0)
                    if g <= 0.0:
                        continue
                    out.append((g / max(0.3, o["weight"]), g, o))
                out.sort(key=lambda z: (-z[0], z[2]["id"]))
                sel = []
                wsum = 0.0
                gsum = 0.0
                for (_, g, o) in out:
                    if wsum + o["weight"] > cap + 1e-9:
                        continue
                    sel.append(o)
                    wsum += o["weight"]
                    gsum += g
                    if len(sel) >= 8:
                        break
                used = self._leg_drain(lg, base, wsum, s)
                return sel, gsum, used, t_b

            sel, gsum, used, t_b = evaluate(t + 1, 0.0)
            if not sel:
                continue
            need_m = used * P["M1"] + P["M0"]
            wait = 0
            if need_m > b:
                if need_m > maxb:
                    continue
                wait = self._charge_wait(hub["id"], need_m - b)
                sel, gsum, used, t_b = evaluate(t + 1 + wait, 0.0)
                if not sel:
                    continue
            r_there = self._rate(hb["id"], cap)
            f = 1.0 - (r_there / r_here if r_here > 1e-9 else 1.0)
            bk = P["RETK"] * max(0.0, f) * _hyp(hb["x"] - hub["x"], hb["y"] - hub["y"]) / s
            dur = (t_b + 1 - t) + P["CH"] * used / CHARGE_RATE + bk
            util = gsum - lam * dur
            cand = (util, -wait, hb["id"])
            if best is None or cand > best[0]:
                best = (cand, wait, sel, gsum, used, hb["id"])
        if best is None:
            return None
        return {"util": best[0][0], "wait": best[1], "orders": best[2], "gain": best[3], "need": best[4],
                "relay": best[5]}

    def _best_any(self, d, hub, claimed):
        a = self._best_trip(d, hub, claimed)
        r = self._best_trunk(d, hub, claimed)
        if r is None:
            return a
        if a is None:
            return r
        ka = (a["util"], -a["wait"])
        kr = (r["util"], -r["wait"])
        return r if kr > ka else a

    def _demand(self, hub_id, cap, eta, claimed):
        t = self.tick
        tot = 0.0
        for o in self.incoming.get(hub_id, ()):
            if o["weight"] <= cap + 1e-9 and o["expire_tick"] >= t + eta + 6:
                tot += o["_v"]
        for o in self.avail.get(hub_id, ()):
            if o["id"] in claimed or o["weight"] > cap + 1e-9:
                continue
            if o["expire_tick"] < t + eta + 6:
                continue
            v = o["_v"]
            if o["deadline_tick"] < t + eta + 6:
                v *= P["LATE"]
            tot += v
        tot += self._rate(hub_id, cap) * P["HOR"]
        return tot

    def _hub_score(self, d, hub, eta, claimed, supply):
        dem = self._demand(hub["id"], d["max_payload"], eta, claimed) + P["BASEV"]
        sc = dem / (1.0 + P["SUPK"] * max(0, supply.get(hub["id"], 0))) / (eta + P["ETA0"])
        wq = self._end_wait(hub["id"], self.tick + eta, d["battery"] / d["max_battery"] - 0.03 * eta)
        if wq > 0.0:
            sc = sc * (eta + P["ETA0"]) / (eta + P["ETA0"] + wq)
        if hub["id"] in self.hub_blocked:
            sc *= 0.05
        return sc

    def _choose_hub(self, d, claimed, supply, here=None):
        """Pick the hub an empty drone should fly to. Returns hub dict or None."""
        t = self.tick
        s = d["max_speed"]
        base = self.specs[d["drone_class"]]["base_drain"]
        best = None
        cheapest = None
        for h in self.hubs:
            if here is not None and h["id"] == here["id"]:
                continue
            lg = self._leg(d["x"], d["y"], h["x"], h["y"], s, t, DOCK_R - 3.0)
            need = self._leg_drain(lg, base, d["payload_weight"], s)
            if cheapest is None or need < cheapest[0]:
                cheapest = (need, h)
            if need * P["M1"] + P["M0"] > d["battery"]:
                continue
            sc = self._hub_score(d, h, lg[0], claimed, supply)
            cand = (sc, h["id"])
            if best is None or cand > best[0]:
                best = (cand, h)
        if best is not None:
            return best[1], best[0][0]
        if cheapest is not None and here is None:
            return cheapest[1], 0.0
        return None, 0.0

    # ------------------------------------------------------------------ core
    def _hub_at(self, d):
        best = None
        bd = 1e18
        for h in self.hubs:
            dd = _hyp(h["x"] - d["x"], h["y"] - d["y"])
            if dd < bd:
                bd = dd
                best = h
        if best is not None and bd <= DOCK_R - 0.3:
            return best
        return None

    def _decide(self, state):
        self._ingest(state)
        t = self.tick
        acts = []
        claimed = set()
        drones = [d for d in state["drones"] if not d.get("crashed")]
        at_hub = {}
        for d in drones:
            at_hub[d["id"]] = self._hub_at(d)

        # supply: empty drones sitting at or flying to each hub
        supply = {h["id"]: 0 for h in self.hubs}
        for d in drones:
            if d["cargo"]:
                continue
            h = at_hub[d["id"]]
            if h is not None:
                supply[h["id"]] += 1
            else:
                pl = self.plan.get(d["id"])
                if pl and pl.get("hub") in supply:
                    supply[pl["hub"]] += 1

        # drones that will want a charging pad at each hub soon
        self.padq = {h["id"]: 0 for h in self.hubs}
        for d in drones:
            if d["battery"] >= 0.6 * d["max_battery"]:
                continue
            h = at_hub[d["id"]]
            pl = self.plan.get(d["id"]) or {}
            if h is not None and not d["cargo"]:
                self.padq[h["id"]] += 1
            else:
                tg = pl.get("relay") or pl.get("hub") or pl.get("goto")
                if tg in self.padq:
                    self.padq[tg] += 1
        self.incoming = {}
        for d in drones:
            rb = (self.plan.get(d["id"]) or {}).get("relay")
            if rb is not None and d["cargo"]:
                lst = self.incoming.setdefault(rb, [])
                for c in d["cargo"]:
                    if c in self.orders:
                        lst.append(self.orders[c])

        ready = []
        for d in drones:
            did = d["id"]
            hub = at_hub[did]
            pl = self.plan.get(did) or {}
            if d["cargo"]:
                acts.append(self._cargo_step(d, hub))
                continue
            zid = pl.get("recon")
            if zid is not None:
                if zid in self.recon_done:
                    self.plan[did] = {}
                    pl = {}
                else:
                    a = self._recon_step(d, zid)
                    if a is not None:
                        acts.append(a)
                        continue
                    self.plan[did] = {}
                    pl = {}
            if hub is None:
                acts.append(self._return_step(d, pl, claimed, supply))
                continue
            if pl.get("goto") and pl.get("goto") != hub["id"]:
                gh = self.hub_by_id.get(pl["goto"])
                if gh is not None and _hyp(gh["x"] - d["x"], gh["y"] - d["y"]) > DOCK_R - 0.3:
                    acts.append(self._to_hub(d, gh, "repo_" + gh["id"]))
                    continue
            self.plan[did] = {}
            ready.append(d)

        # same-tick relay handoff: cargo a relay drone unloads this tick can be loaded in the same tick
        # by any drone that acts later in fleet order (the engine executes actions in that order)
        self.didx = {}
        for i, d in enumerate(state["drones"]):
            self.didx[d["id"]] = i
        self.handoff = {}
        if P["HANDOFF"]:
            for a in acts:
                if a is not None and a.get("type") == "UNLOAD" and a.get("debug_label") == "relay_drop":
                    lst = self.handoff.setdefault(a["hub_id"], [])
                    for oid in a["order_ids"]:
                        o = self.orders.get(oid)
                        if o is not None:
                            lst.append((self.didx.get(a["drone_id"], 10 ** 6), o))
        self._plan_ready(ready, at_hub, claimed, supply, acts)
        return [a for a in acts if a is not None]

    # ----------------------------------------------------------- cargo logic
    def _cargo_step(self, d, hub):
        t = self.tick
        did = d["id"]
        s = d["max_speed"]
        base = self.specs[d["drone_class"]]["base_drain"]
        cargo = [self.orders[c] for c in d["cargo"] if c in self.orders]
        if not cargo:
            return {"type": "IDLE", "drone_id": did}
        x = d["x"]
        y = d["y"]
        plr = self.plan.get(did) or {}
        rb = plr.get("relay")
        if rb is not None:
            hbx = self.hub_by_id.get(rb)
            if hbx is None:
                plr.pop("relay", None)
            elif hub is not None and hub["id"] == rb:
                self.plan[did] = {}
                return {"type": "UNLOAD", "drone_id": did, "hub_id": hub["id"],
                        "order_ids": [o["id"] for o in cargo], "debug_label": "relay_drop"}
            elif hub is not None and hub["id"] != plr.get("relay_from"):
                self.plan[did] = {}
                return {"type": "UNLOAD", "drone_id": did, "hub_id": hub["id"],
                        "order_ids": [o["id"] for o in cargo], "debug_label": "relay_abort"}
            else:
                if hub is not None and self._zone_at(x, y)[0] is not None:
                    return {"type": "IDLE", "drone_id": did, "debug_label": "nfz_wait"}
                if hub is not None:
                    lg = self._leg(x, y, hbx["x"], hbx["y"], s, t, DOCK_R - 3.0)
                    need = self._leg_drain(lg, base, d["payload_weight"], s)
                    if need * 1.06 + 2.0 > d["battery"]:
                        hs = self.hstate.get(hub["id"], {})
                        if hs.get("power_status", "ONLINE") != "OUTAGE" and d["battery"] < d["max_battery"] - 0.01:
                            return {"type": "CHARGE", "drone_id": did, "hub_id": hub["id"], "debug_label": "charge_relay"}
                        self.plan[did] = {}
                        return {"type": "UNLOAD", "drone_id": did, "hub_id": hub["id"],
                                "order_ids": [o["id"] for o in cargo], "debug_label": "relay_abort"}
                    return self._to_hub(d, hbx, "trunk_" + rb)
                # airborne: keep going if the simulated flight reaches, otherwise the best reachable hub
                dv = plr.get("div")
                if dv is not None and dv in self.hub_by_id:
                    return self._to_hub(d, self.hub_by_id[dv], "trunk_div")
                txh, tyh, srh, alh = self._hub_target(hbx)
                u0, n0, ok0, _ex, _ey = self._sim_to(d, x, y, d["battery"], d["payload_weight"], txh, tyh, srh, 0, alh)
                if ok0 and u0 * 1.03 + 0.8 <= d["battery"]:
                    return self._to_hub(d, hbx, "trunk_" + rb)
                home, h_est = self._sim_home(d, x, y, d["battery"], d["payload_weight"], 0, 3)
                if home is not None and home[1]["id"] != rb and (not ok0 or home[0] < u0 * 0.85):
                    plr["div"] = home[1]["id"]
                    plr["relay"] = home[1]["id"]
                    return self._to_hub(d, home[1], "trunk_div")
                return self._to_hub(d, hbx, "trunk_" + rb)
        # deliver anything already in range
        here = None
        for o in cargo:
            if _hyp(o["x"] - x, o["y"] - y) <= DROP_R - 0.05:
                if here is None or o["_v"] > here["_v"]:
                    here = o
        if here is not None:
            return {"type": "DELIVER", "drone_id": did, "order_id": here["id"], "debug_label": "deliver"}
        pl = self.plan.get(did) or {}
        if pl.get("rtb"):
            if hub is None:
                h0 = self.hub_by_id.get(pl["rtb"])
                if h0 is None:
                    need0, h0, _ = self._ret_need(x, y, d["payload_weight"], d, t)
                return self._to_hub(d, h0, "rtb_low")
            pl.pop("rtb", None)
        cargo = cargo[:5]
        n = len(cargo)
        legs0 = [self._leg(x, y, o["x"], o["y"], s, t, DROP_R - 2.5) for o in cargo]
        best = None
        idx = list(range(n))
        seqs = []
        for r in range(n, 0, -1):
            for comb in combinations(idx, r):
                for seq in permutations(comb):
                    seqs.append(seq)
            if n > 3:
                break
        if n > 3:
            for r in range(n - 1, 0, -1):
                for comb in combinations(idx, r):
                    seqs.append(comb)
        cache = {}
        for seq in seqs:
            tt = t
            pay = d["payload_weight"]
            used = 0.0
            gain = 0.0
            prev = -1
            okseq = True
            for i in seq:
                o = cargo[i]
                if prev < 0:
                    lg = legs0[i]
                else:
                    lg = cache.get((prev, i))
                    if lg is None:
                        a = cargo[prev]
                        lg = self._leg(a["x"], a["y"], o["x"], o["y"], s, t + 5, 8.0)
                        cache[(prev, i)] = lg
                used += self._leg_drain(lg, base, pay, s)
                tt += lg[0]
                if tt > o["expire_tick"] or tt >= self.max_ticks or self._drop_blocked(o, tt):
                    okseq = False
                    break
                g = self._val(o, tt, t)
                if g <= 0.0:
                    okseq = False
                    break
                gain += g
                used += 0.3
                tt += 1
                pay -= o["weight"]
                prev = i
            if not okseq:
                continue
            last = cargo[prev]
            rn = self._ret_need(last["x"], last["y"], max(0.0, pay), d, tt)
            hov = (self.max_ticks - tt) * HOVER * STORM_MULT + 1.0
            need = used + min(rn[0], hov)
            cand = (gain / max(1.0, (tt - t) + 2.0), -need, tuple(cargo[i]["id"] for i in seq))
            if best is None or cand > best[0]:
                best = (cand, seq, need)
        if best is None:
            # nothing in the hold can be delivered any more: bring it back and hand it over
            if hub is not None:
                return {"type": "UNLOAD", "drone_id": did, "hub_id": hub["id"],
                        "order_ids": [o["id"] for o in cargo], "debug_label": "unload_dead"}
            need0, h0, _ = self._ret_need(x, y, d["payload_weight"], d, t)
            return self._to_hub(d, h0, "rtb_cargo")
        seq, need = best[1], best[2]
        if hub is not None:
            live, pend = self._zone_at(x, y)
            hs = self.hstate.get(hub["id"], {})
            can_ch = hs.get("power_status", "ONLINE") != "OUTAGE" and d["battery"] < d["max_battery"] - 0.01
            if live is not None:
                # docked inside a live no-fly zone: leaving would be a violation
                if can_ch:
                    return {"type": "CHARGE", "drone_id": did, "hub_id": hub["id"], "debug_label": "nfz_wait"}
                return {"type": "IDLE", "drone_id": did, "debug_label": "nfz_wait"}
            if pend is not None and d["battery"] < need * P["M1"] + P["M0"]:
                # the zone will close over this hub before we are charged: hand the cargo back
                self.plan[did] = {}
                return {"type": "UNLOAD", "drone_id": did, "hub_id": hub["id"],
                        "order_ids": [o["id"] for o in cargo], "debug_label": "unload_nfz"}
            need_m = need * P["M1"] + P["M0"]
            if d["battery"] < need_m:
                hs = self.hstate.get(hub["id"], {})
                if hs.get("power_status", "ONLINE") != "OUTAGE" and d["battery"] < d["max_battery"] - 0.01:
                    return {"type": "CHARGE", "drone_id": did, "hub_id": hub["id"], "debug_label": "charge_cargo"}
                if d["battery"] < need * 1.03 + 1.0:
                    return {"type": "UNLOAD", "drone_id": did, "hub_id": hub["id"],
                            "order_ids": [o["id"] for o in cargo], "debug_label": "unload_nopower"}
        tgt = cargo[seq[0]]
        return self._move(d, tgt["x"], tgt["y"], DROP_R - 2.5, "drop_" + tgt["id"])

    # ----------------------------------------------------------- recon logic
    def _recon_step(self, d, zid):
        z = self.recon.get(zid)
        if z is None:
            return None
        t = self.tick
        sr = d["sensor_radius"]
        dd = _hyp(z["x"] - d["x"], z["y"] - d["y"])
        if t > int(z["expire_tick"]):
            return None
        if dd <= sr - 4.0:
            if t < int(z["active_tick"]):
                # arrived early: hold only if cheap, otherwise give up
                if int(z["active_tick"]) - t <= 3 and self._hub_at(d) is None:
                    return {"type": "IDLE", "drone_id": d["id"], "debug_label": "recon_wait"}
                if self._hub_at(d) is not None:
                    return {"type": "IDLE", "drone_id": d["id"], "debug_label": "recon_wait"}
            return None
        return self._move(d, z["x"], z["y"], sr - 8.0, "recon_" + zid)

    def _recon_option(self, d, hub):
        """Best recon sweep for a docked drone: (util, zone_id) or None."""
        t = self.tick
        s = d["max_speed"]
        base = self.specs[d["drone_class"]]["base_drain"]
        sr = d["sensor_radius"]
        best = None
        avg_v = self.sum_v / max(1, len(self.seen)) if self.seen else 300.0
        if self._zone_at(d["x"], d["y"])[0] is not None:
            return None
        for zid, z in self.recon.items():
            if zid in self.recon_done:
                continue
            own = self.recon_owner.get(zid)
            if own is not None and own != d["id"]:
                od = self._drone_by_id.get(own)
                if od is not None and (self.plan.get(own) or {}).get("recon") == zid:
                    continue
            cnt = int(z.get("hidden_order_count", 0) or 0)
            if cnt <= 0:
                continue
            lg = self._leg(d["x"], d["y"], z["x"], z["y"], s, t + 1, sr - 8.0)
            arrive = t + lg[0]
            if arrive < int(z["active_tick"]) or arrive > int(z["expire_tick"]) - 1:
                continue
            if arrive > self.max_ticks - 25:
                continue
            ln = _hyp(z["x"] - d["x"], z["y"] - d["y"])
            if ln > 1e-6:
                px = d["x"] + (z["x"] - d["x"]) / ln * lg[1]
                py = d["y"] + (z["y"] - d["y"]) / ln * lg[1]
            else:
                px, py = d["x"], d["y"]
            rn = self._ret_need(px, py, 0.0, d, arrive)
            need = self._leg_drain(lg, base, 0.0, s) + rn[0]
            if need * P["M1"] + P["M0"] > d["battery"]:
                continue
            dur = lg[0] + rn[2] + P["CH"] * need / CHARGE_RATE
            util = cnt * avg_v * P["RECON_F"] - self._lam() * dur
            cand = (util, zid)
            if best is None or cand > best:
                best = cand
        return best

    # ------------------------------------------------------ empty-flight logic
    def _return_step(self, d, pl, claimed, supply):
        t = self.tick
        did = d["id"]
        # end of game: hovering is cheaper than flying home if the battery lasts
        hid = pl.get("hub") or pl.get("goto")
        hub = self.hub_by_id.get(hid) if hid else None
        if hub is not None:
            lg = self._leg(d["x"], d["y"], hub["x"], hub["y"], d["max_speed"], t, DOCK_R - 3.0)
            need = self._leg_drain(lg, self.specs[d["drone_class"]]["base_drain"], 0.0, d["max_speed"])
            if need * 1.04 + 1.0 > d["battery"] or hub["id"] in self.hub_blocked:
                hub = None
        if hub is None:
            hub, _ = self._choose_hub(d, claimed, supply)
            if hub is None:
                return {"type": "IDLE", "drone_id": did}
            self.plan[did] = {"hub": hub["id"]}
            supply[hub["id"]] = supply.get(hub["id"], 0) + 1
        lg = self._leg(d["x"], d["y"], hub["x"], hub["y"], d["max_speed"], t, DOCK_R - 3.0)
        if P["SIM"]:
            est = self._leg_drain(lg, self.specs[d["drone_class"]]["base_drain"], 0.0, d["max_speed"])
            if d["battery"] < est * P["SIM_TRIG"] + 8.0:
                txh, tyh, srh, alh = self._hub_target(hub)
                u0, n0, ok0, _ex, _ey = self._sim_to(d, d["x"], d["y"], d["battery"], 0.0, txh, tyh, srh, 0, alh)
                if not ok0 or u0 * 1.02 + 0.5 > d["battery"]:
                    home, h_est = self._sim_home(d, d["x"], d["y"], d["battery"], 0.0, 0, 3)
                    if home is not None and home[1]["id"] != hub["id"] and (not ok0 or home[0] < u0 * 0.9):
                        hub = home[1]
                        self.plan[did] = {"hub": hub["id"]}
                        lg = self._leg(d["x"], d["y"], hub["x"], hub["y"], d["max_speed"], t, DOCK_R - 3.0)
        if t + lg[0] >= self.max_ticks - 1 and d["battery"] >= self._hover_need(t):
            if self._inside_hard(d["x"], d["y"]) is None:
                in_st = False
                near_nfz = False
                for z in self.nfzs:
                    if _hyp(d["x"] - z[0], d["y"] - z[1]) <= z[2] + 6.0:
                        near_nfz = True
                        break
                if not in_st and not near_nfz:
                    return {"type": "IDLE", "drone_id": did, "debug_label": "hover_end"}
        return self._to_hub(d, hub, "to_" + hub["id"])

    # ------------------------------------------------------ docked decisions
    def _plan_ready(self, ready, at_hub, claimed, supply, acts):
        t = self.tick
        self._drone_by_id = {d["id"]: d for d in self.state["drones"]}
        best = {}
        rec = {}
        pending = []
        stuck = set()
        for d in ready:
            hub = at_hub[d["id"]]
            live, pend = self._zone_at(d["x"], d["y"])
            if live is not None:
                # docked inside a live no-fly zone: leaving would be a violation, so sit it out
                stuck.add(d["id"])
                best[d["id"]] = None
                rec[d["id"]] = None
                pending.append(d)
                continue
            if pend is not None:
                dp = self.hub_dock.get(hub["id"])
                if dp is not None:
                    acts.append(self._move(d, dp[0], dp[1], 0.6, "sidestep", True))
                    continue
                # hub will be swallowed by the zone: evacuate if another hub is reachable
                oh, _sc = self._choose_hub(d, claimed, supply, here=hub)
                lead = pend[3] - t
                if oh is not None and oh["id"] not in self.hub_blocked:
                    hs0 = self.hstate.get(hub["id"], {})
                    can_charge = hs0.get("power_status", "ONLINE") != "OUTAGE" and d["battery"] < d["max_battery"] - 0.01
                    if lead <= 5 or not can_charge:
                        self.plan[d["id"]] = {"goto": oh["id"], "hub": oh["id"]}
                        acts.append(self._to_hub(d, oh, "evac_" + oh["id"]))
                        continue
            best[d["id"]] = self._best_any(d, hub, claimed)
            rec[d["id"]] = self._recon_option(d, hub) if self.recon else None
            pending.append(d)
        zones_taken = set()
        lam0 = self._lam()
        tries = {}
        banned = {}
        while pending:
            pick = None
            for d in pending:
                did = d["id"]
                bt = best[did]
                u_trip = bt["util"] if (bt is not None and bt["wait"] == 0) else -1e18
                rc = rec[did]
                u_rec = rc[0] if (rc is not None and rc[1] not in zones_taken) else -1e18
                u = max(u_trip, u_rec)
                if u <= -lam0 * P["WAITK"]:
                    # worse than waiting a few ticks for the next order: stay available
                    continue
                cand = (u, did)
                if pick is None or cand > pick[0]:
                    pick = (cand, d, u_rec > u_trip)
            if pick is None:
                break
            d = pick[1]
            did = d["id"]
            hub = at_hub[did]
            pending.remove(d)
            supply[hub["id"]] = max(0, supply.get(hub["id"], 0) - 1)
            if pick[2]:
                zid = rec[did][1]
                zones_taken.add(zid)
                self.recon_owner[zid] = did
                self.plan[did] = {"recon": zid}
                z = self.recon[zid]
                acts.append(self._move(d, z["x"], z["y"], d["sensor_radius"] - 8.0, "recon_" + zid))
                continue
            bt = best[did]
            ids = [o["id"] for o in bt["orders"]]
            if P["SIM"] and tries.get(did, 0) < 3:
                if bt.get("relay"):
                    hbq = self.hub_by_id[bt["relay"]]
                    txh, tyh, srh, alh = self._hub_target(hbq)
                    wsum = d["payload_weight"]
                    for o in bt["orders"]:
                        wsum += o["weight"]
                    u0, n0, ok0, _ex, _ey = self._sim_to(d, d["x"], d["y"], d["battery"], wsum, txh, tyh, srh, 1, alh)
                    okt = ok0 and u0 * P["SM1"] + P["SM0"] <= d["battery"]
                else:
                    okt = self._sim_tour(d, bt["orders"])
                if not okt:
                    # the simulated flight does not fit: drop this plan and look for another
                    tries[did] = tries.get(did, 0) + 1
                    bset = banned.setdefault(did, set())
                    for i in ids:
                        bset.add(i)
                    best[did] = self._best_any(d, hub, claimed | bset)
                    pending.append(d)
                    supply[hub["id"]] = supply.get(hub["id"], 0) + 1
                    continue
            for i in ids:
                claimed.add(i)
            if bt.get("relay"):
                self.plan[did] = {"tour": ids, "relay": bt["relay"], "relay_from": hub["id"]}
                lab = "relay%d_%s" % (len(ids), bt["relay"])
            else:
                self.plan[did] = {"tour": ids}
                lab = "load%d_%s" % (len(ids), bt["orders"][0]["priority"][:4])
            acts.append({"type": "LOAD", "drone_id": did, "hub_id": hub["id"], "order_ids": ids,
                         "debug_label": lab})
            idset = set(ids)
            for o2 in pending:
                if at_hub[o2["id"]]["id"] != hub["id"]:
                    continue
                b2 = best[o2["id"]]
                if b2 is not None and any(o["id"] in idset for o in b2["orders"]):
                    best[o2["id"]] = self._best_any(o2, hub, claimed | banned.get(o2["id"], set()))

        for d in pending:
            did = d["id"]
            hub = at_hub[did]
            hs = self.hstate.get(hub["id"], {})
            powered = hs.get("power_status", "ONLINE") != "OUTAGE"
            bt = best[did]
            frac = d["battery"] / d["max_battery"]
            full = d["battery"] >= d["max_battery"] - 0.01
            if bt is not None and powered and not full:
                acts.append({"type": "CHARGE", "drone_id": did, "hub_id": hub["id"], "debug_label": "charge_for_trip"})
                continue
            if bt is not None and bt["util"] <= -lam0 * P["WAITK"]:
                bt = None
            # consider relocating
            here_sc = self._hub_score(d, hub, 0, claimed, {k: (v - 1 if k == hub["id"] else v) for k, v in supply.items()})
            if bt is not None:
                here_sc *= 2.0
            tgt = None
            if frac >= P["REPO_BATT"] or not powered:
                oh, osc = self._choose_hub(d, claimed, supply, here=hub)
                if oh is not None and osc > here_sc * P["REPO_GAIN"]:
                    if self._demand(oh["id"], d["max_payload"], 0, claimed) > 0.0 or (not powered and frac < 0.6):
                        tgt = oh
            if did in stuck:
                tgt = None
            if tgt is not None:
                self.plan[did] = {"goto": tgt["id"], "hub": tgt["id"]}
                supply[tgt["id"]] = supply.get(tgt["id"], 0) + 1
                supply[hub["id"]] = max(0, supply.get(hub["id"], 0) - 1)
                acts.append(self._to_hub(d, tgt, "repo_" + tgt["id"]))
                continue
            if powered and not full:
                acts.append({"type": "CHARGE", "drone_id": did, "hub_id": hub["id"], "debug_label": "top_up"})
            else:
                acts.append({"type": "IDLE", "drone_id": did, "debug_label": "idle"})


# ------------------------------------------------------------------- drafting
def _draft(config):
    budget = int(config.get("fleet_budget", 1000))
    max_size = int(config.get("max_fleet_size", 14))
    specs = config.get("drone_specs") or {}
    cost = {}
    for k in ("SCOUT", "RUNNER", "HEAVY"):
        src = specs.get(k) if k in specs else DRONE_SPECS[k]
        cost[k] = int(src["cost"])
    hubs = list(config.get("hubs", []))
    if not hubs:
        return None
    mode = P["FLEET"]
    if isinstance(mode, (list, tuple)):
        ns, nr, nh = int(mode[0]), int(mode[1]), int(mode[2])
    else:
        nh = int(P["NH"]) if budget >= P["HEAVY_MIN"] else 0
        rem = budget - nh * cost["HEAVY"]
        nr = int(P["RFRAC"] * rem / cost["RUNNER"])
        ns = max(0, (rem - nr * cost["RUNNER"]) // cost["SCOUT"])
    # trim to the fleet-size cap and budget
    while ns + nr + nh > max_size and ns > 0:
        ns -= 1
    while ns * cost["SCOUT"] + nr * cost["RUNNER"] + nh * cost["HEAVY"] > budget:
        if ns > 0:
            ns -= 1
        elif nr > 0:
            nr -= 1
        elif nh > 0:
            nh -= 1
        else:
            break
    left = budget - (ns * cost["SCOUT"] + nr * cost["RUNNER"] + nh * cost["HEAVY"])
    # upgrade scouts to runners with leftover credits
    while P["UPG"] and left >= cost["RUNNER"] - cost["SCOUT"] and ns > 0 and not isinstance(mode, (list, tuple)):
        ns -= 1
        nr += 1
        left -= cost["RUNNER"] - cost["SCOUT"]
    classes = ["SCOUT"] * ns + ["RUNNER"] * nr + ["HEAVY"] * nh
    if not classes:
        classes = ["SCOUT"]
    # interleave classes so every hub gets a mix
    order = sorted(hubs, key=lambda h: (-int(h.get("charge_pads", 1)), str(h["id"])))
    load = {h["id"]: 0.0 for h in order}
    out = []
    for kind in ("HEAVY", "RUNNER", "SCOUT"):
        per = {h["id"]: 0 for h in order}
        for c in classes:
            if c != kind:
                continue
            pick = min(order, key=lambda h: (per[h["id"]], load[h["id"]] / max(1, int(h.get("charge_pads", 1))), str(h["id"])))
            per[pick["id"]] += 1
            load[pick["id"]] += 1.0
            out.append({"drone_class": c, "home_hub": pick["id"]})
    if P["CARRIERS_FIRST"]:
        rank = {"HEAVY": 0, "RUNNER": 1, "SCOUT": 2}
    else:
        rank = {"SCOUT": 0, "RUNNER": 1, "HEAVY": 2}
    out.sort(key=lambda e: (rank[e["drone_class"]], e["home_hub"]))
    return out
