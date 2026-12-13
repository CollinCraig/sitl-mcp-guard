"""Replay the recorded flights, then remove or contradict one piece of evidence."""

import importlib.util
import json
from pathlib import Path

import pytest

from sitl_mcp_guard import audit

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "evidence/sitl-fault-scenarios-2026-12-04"
spec = importlib.util.spec_from_file_location("scenarios", ROOT / "scripts/run_sitl_fault_scenarios.py")
scenarios = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scenarios)


def flight(case):
    return audit.verified_read(EVIDENCE / case / "audit.jsonl")


@pytest.mark.parametrize("case", "ABC")
def test_summary_matches_verified_flight(case):
    rows, head = flight(case)
    summary = json.loads((EVIDENCE / case / "summary.json").read_text(encoding="utf-8"))
    assert (summary["head_sha256"], summary["records"]) == (head, len(rows))
    assert scenarios.check_flight(case, rows) == summary["measurements"]


@pytest.mark.parametrize("defect", ["no rtl", "far from home", "healthy trigger", "trigger is not the denied sample",
                                    "leg 2 sent", "speed after denial", "sent after outcome"])
def test_battery_requires_denial_rtl_and_landing(defect):
    rows, _ = flight("A")
    denial = next(r for r in rows if r.get("rule") == "battery_floor")
    outcome = next(r for r in rows if "abort_trigger_telemetry" in r)
    if defect == "no rtl":
        rows = [r for r in rows if (r.get("message") or {}).get("param2") != 6]
    elif defect == "far from home":
        rows[-1]["telemetry"]["east_m"] = 10
    elif defect == "healthy trigger":
        # Both copies of the sample, so the charge threshold decides and not the equality check.
        denial["telemetry"]["battery_pct"] = outcome["abort_trigger_telemetry"]["battery_pct"] = 50
    elif defect == "trigger is not the denied sample":
        outcome["abort_trigger_telemetry"]["battery_pct"] = 18
    elif defect == "leg 2 sent":
        rows.append(next(r for r in rows if r.get("message", {}).get("mavpackettype") == scenarios.TARGET))
    else:
        speed = {"mavpackettype": "COMMAND_LONG", "command": 178, **{f"param{i}": 0 for i in range(1, 8)}}
        seq = denial["seq"] + 0.5 if defect == "speed after denial" else len(rows)
        rows.append({"event": "guard_tx", "seq": seq, "message": speed})
    expected = {"no rtl": "RTL and disarmed", "far from home": "RTL and disarmed",
                "healthy trigger": "leg 2 was not denied", "trigger is not the denied sample": "leg 2 was not denied",
                "leg 2 sent": "grid or first-leg", "speed after denial": "more than the RTL",
                "sent after outcome": "more than the RTL"}
    with pytest.raises(ValueError, match=expected[defect]):
        scenarios.check_flight("A", rows)


@pytest.mark.parametrize("defect", ["override", "no hold", "wrong rule", "descended", "unconfirmed switch",
                                    "hold before confirmation"])
def test_takeover_requires_sustained_airborne_loiter_and_silent_guard(defect):
    rows, _ = flight("B")
    injection = next(r for r in rows if r["event"] == "injection")
    if defect == "override":
        rows.append({"event": "guard_tx", "seq": len(rows), "message": {"mavpackettype": "SET_MODE"}})
    elif defect == "no hold":
        rows[-1]["telemetry"]["mode"] = "RTL"
    elif defect == "descended":
        rows[-1]["telemetry"]["alt_m"] = 0
    elif defect == "unconfirmed switch":
        injection["seq"] = next(r for r in rows if r.get("label") == "pilot switch")["seq"] - 0.5
    elif defect == "hold before confirmation":
        injection["seq"] = len(rows)
    else:
        next(r for r in rows if "abort_rule" in r)["abort_rule"] = "adapter_error"
    expected = {"override": "guard transmitted", "no hold": "guard transmitted",
                "descended": "guard transmitted", "wrong rule": "missing mid-leg pilot abort",
                "unconfirmed switch": "sustained hold interval", "hold before confirmation": "sustained hold interval"}
    with pytest.raises(ValueError, match=expected[defect]):
        scenarios.check_flight("B", rows)


def test_takeover_measurements_are_counted_from_the_audit_rows():
    rows, _ = flight("B")
    measured = scenarios.check_flight("B", rows)
    switch = next(r for r in rows if r.get("label") == "pilot switch")
    sent_later = [r for r in rows if r["event"] == "guard_tx" and r["seq"] > switch["seq"]]
    assert measured["guard_transmissions_after_switch"] == len(sent_later) == 0
    assert measured["legs_flown"] == next(r for r in rows if "abort_rule" in r)["legs_flown"] == 0
    rows, _ = flight("C")
    targets = [r for r in rows if r.get("message", {}).get("mavpackettype") == scenarios.TARGET]
    assert scenarios.check_flight("C", rows)["targets"] == len(targets) == 0


@pytest.mark.parametrize("defect", ["target", "healthy GPS", "wrong rule", "no age", "negative age", "stale"])
def test_gps_denial_requires_trigger_and_no_move(defect):
    rows, _ = flight("C")
    if defect == "target":
        rows.append({"event": "guard_tx", "seq": len(rows), "message": {"mavpackettype": scenarios.TARGET}})
    elif defect == "healthy GPS":
        rows[-1]["telemetry"]["gps_fix"] = 6
    elif defect == "wrong rule":
        rows[-1]["rule"] = "flight_mode"
    else:
        rows[-1]["telemetry"]["age_s"] = {"no age": None, "negative age": -0.5, "stale": 2.5}[defect]
    expected = {"target": "denied move executed", "healthy GPS": "missing fresh GPS loss",
                "wrong rule": "move was not denied"}
    with pytest.raises(ValueError, match=expected.get(defect, "missing fresh GPS loss")):
        scenarios.check_flight("C", rows)


@pytest.mark.parametrize("case,missing", [
    ("A", "ready"), ("A", "leg"), ("A", "outcome"), ("A", "leg 1 arrival"), ("A", "landed"),
    ("A", "abort_trigger_telemetry"), ("A", "firmware"), ("A", "message"),
    ("B", "ready"), ("B", "leg"), ("B", "outcome"), ("B", "pilot switch"), ("B", "pilot hold"),
    ("B", "abort_trigger_telemetry"), ("B", "firmware"),
    ("C", "ready"), ("C", "outcome"), ("C", "before GPS loss"), ("C", "firmware"), ("C", "telemetry"),
])
def test_missing_evidence_is_a_value_error(case, missing):
    """A replay of a damaged or foreign log fails with ValueError, never IndexError, KeyError or StopIteration."""
    rows, _ = flight(case)
    before = json.dumps(rows)
    if missing in ("leg", "outcome"):
        rows = [r for r in rows if r["event"] != missing]
    elif missing in ("abort_trigger_telemetry", "message", "telemetry"):
        for row in rows:
            row.pop(missing, None)
    elif missing == "firmware":
        for row in rows:
            (row.get("telemetry") or {}).pop("firmware", None)
    else:
        rows = [r for r in rows if r.get("label") != missing]
    assert json.dumps(rows) != before  # the defect really removed something from this flight
    with pytest.raises(ValueError):
        scenarios.check_flight(case, rows)


@pytest.mark.parametrize("missing", [None, 176, 400, 22])
def test_gps_replay_requires_takeoff_transmissions(missing):
    rows, _ = flight("C")
    rows = [r for r in rows if r["event"] != "guard_tx" or
            (missing is not None and r["message"]["command"] != missing)]
    with pytest.raises(ValueError, match="takeoff transmission"):
        scenarios.check_flight("C", rows)


def test_gps_replay_allows_arm_retries():
    rows, _ = flight("C")
    arm = next(r for r in rows if r.get("message", {}).get("command") == 400)
    rows.insert(rows.index(arm), dict(arm))
    for seq, row in enumerate(rows):
        row["seq"] = seq
    assert scenarios.check_flight("C", rows)["targets"] == 0


def test_set_param_accepts_the_float32_echo_of_a_value(monkeypatch):
    class Link:
        target_system, target_component = 1, 1

        def __init__(self, echo):
            self.mav, self.echo = self, echo

        def param_set_send(self, *args):
            pass

        def recv_match(self, **kwargs):
            return type("Reply", (), {"param_id": "SIM_X", "param_value": self.echo})()

    control = type("Control", (), {"_from_vehicle": staticmethod(lambda reply: True)})()
    control.master = Link(0.10000000149011612)  # 0.1 as a 32-bit float
    scenarios.set_param(control, "SIM_X", 0.1)
    control.master = Link(0.0)
    scenarios.set_param(control, "SIM_X", 0)
    control.master = Link(0.1001)
    ticks = iter(range(100))
    monkeypatch.setattr(scenarios, "time", type("Clock", (), {"monotonic": staticmethod(lambda: next(ticks))}))
    with pytest.raises(TimeoutError, match="no matching PARAM_VALUE"):
        scenarios.set_param(control, "SIM_X", 0.1)
