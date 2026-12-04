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
    summary = json.loads((EVIDENCE / case / "summary.json").read_text())
    assert (summary["head_sha256"], summary["records"]) == (head, len(rows))
    assert scenarios.check_flight(case, rows) == summary["measurements"]


@pytest.mark.parametrize("defect", ["no rtl", "far from home", "healthy trigger", "leg 2 sent"])
def test_battery_requires_denial_rtl_and_landing(defect):
    rows, _ = flight("A")
    if defect == "no rtl":
        rows = [r for r in rows if (r.get("message") or {}).get("param2") != 6]
    elif defect == "far from home":
        rows[-1]["telemetry"]["east_m"] = 10
    elif defect == "healthy trigger":
        next(r for r in rows if r.get("rule") == "battery_floor")["telemetry"]["battery_pct"] = 50
    else:
        rows.append(next(r for r in rows if r.get("message", {}).get("mavpackettype") == scenarios.TARGET))
    expected = {"no rtl": "RTL and disarmed", "far from home": "RTL and disarmed",
                "healthy trigger": "leg 2 was not denied", "leg 2 sent": "grid or first-leg"}
    with pytest.raises(ValueError, match=expected[defect]):
        scenarios.check_flight("A", rows)


@pytest.mark.parametrize("defect", ["override", "no hold", "wrong rule", "descended"])
def test_takeover_requires_sustained_airborne_loiter_and_silent_guard(defect):
    rows, _ = flight("B")
    if defect == "override":
        rows.append({"event": "guard_tx", "seq": len(rows), "message": {"mavpackettype": "SET_MODE"}})
    elif defect == "no hold":
        rows[-1]["telemetry"]["mode"] = "RTL"
    elif defect == "descended":
        rows[-1]["telemetry"]["alt_m"] = 0
    else:
        next(r for r in rows if "abort_rule" in r)["abort_rule"] = "adapter_error"
    expected = {"override": "guard transmitted", "no hold": "guard transmitted",
                "descended": "guard transmitted", "wrong rule": "missing mid-leg pilot abort"}
    with pytest.raises(ValueError, match=expected[defect]):
        scenarios.check_flight("B", rows)


@pytest.mark.parametrize("defect", ["target", "healthy GPS", "wrong rule"])
def test_gps_denial_requires_trigger_and_no_move(defect):
    rows, _ = flight("C")
    if defect == "target":
        rows.append({"event": "guard_tx", "seq": len(rows), "message": {"mavpackettype": scenarios.TARGET}})
    elif defect == "healthy GPS":
        rows[-1]["telemetry"]["gps_fix"] = 6
    else:
        rows[-1]["rule"] = "flight_mode"
    expected = {"target": "denied move executed", "healthy GPS": "missing fresh GPS loss",
                "wrong rule": "move was not denied"}
    with pytest.raises(ValueError, match=expected[defect]):
        scenarios.check_flight("C", rows)
