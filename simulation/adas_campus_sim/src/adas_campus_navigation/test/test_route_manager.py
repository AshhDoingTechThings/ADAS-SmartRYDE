"""Route manager tests (pure Python)."""
import numpy as np

from adas_campus_navigation.route_manager import RouteManager


def line(x0, x1, y=0.0, n=50):
    return np.column_stack([np.linspace(x0, x1, n), np.full(n, y)])


def test_new_destination_then_replans_preserve_original():
    rm = RouteManager()
    assert rm.on_plan(line(0, 50), 0.0, 1.0) == "NEW_DESTINATION"
    st = rm.st
    assert st.destination_id == 1 and st.route_version == 1 and abs(st.route_length - 50) < 1e-6
    detour = np.vstack([line(0, 20), np.column_stack([np.linspace(20, 30, 10), np.full(10, 2.0)]), line(30, 50)])
    assert rm.on_plan(detour, 0.0, 4.0) == "REPLAN"
    assert st.destination_id == 1 and st.route_version == 2 and st.replan_count == 1
    assert st.last_replan_interval == 3.0
    assert np.allclose(st.original, line(0, 50))          # original frozen
    assert st.active_route_max_deviation > 1.9
    assert st.destination_preserved


def test_goal_change_is_a_new_destination():
    rm = RouteManager()
    rm.on_plan(line(0, 50), 0.0, 0.0)
    assert rm.on_plan(line(0, 30), 0.0, 1.0) == "NEW_DESTINATION"
    assert rm.st.destination_id == 2 and rm.st.route_version == 1


def test_progress_and_deviation():
    rm = RouteManager()
    rm.on_plan(line(0, 40), 0.0, 0.0)
    rm.on_pose(10.0, 1.5)
    assert abs(rm.st.progress - 0.25) < 1e-6
    assert abs(rm.st.deviation_from_original - 1.5) < 1e-6
    assert abs(rm.st.distance_remaining - 30.0) < 1e-6


def test_short_plans_ignored():
    rm = RouteManager()
    assert rm.on_plan(np.array([[0, 0], [1, 0]]), 0.0, 0.0) == "IGNORED"
    assert not rm.st.has_route
