import importlib.util
import io
import json
from pathlib import Path

import pytest


SPEC = importlib.util.spec_from_file_location(
    "prepare_runtime", Path(__file__).parents[2] / "scripts/prepare_runtime.py")
runtime = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runtime)


def status(state="required", **changes):
    return {
        "version": "v0001", "used": 4, "budget": 4, "running": False,
        "rendering": {"running": False}, "coordinator": {"restartRequired": False},
        "migration": {"status": state, "stage": state, "error": "construction inputs unavailable"},
        "pinnedRuntime": True, "updateAvailable": state != "ready", "csrfToken": "private-token",
        **changes,
    }


@pytest.fixture
def dashboard(monkeypatch):
    replies, requests = [], []

    def respond(request, **kwargs):
        requests.append(request)
        return io.BytesIO(json.dumps(replies.pop(0)).encode())

    monkeypatch.setattr(runtime.urllib.request, "urlopen", respond)
    monkeypatch.setattr(runtime.time, "sleep", lambda _: None)
    return replies, requests


def test_prepares_through_the_supported_action_and_keeps_authorization_private(dashboard, capsys):
    replies, requests = dashboard
    replies.extend([status(), {"preparing": True}, status("running"), status("ready", version="v0002")])
    assert runtime.main([]) == 0
    assert [(r.get_method(), r.selector) for r in requests] == [
        ("GET", "/api/status"), ("POST", "/api/upgrade"),
        ("GET", "/api/status"), ("GET", "/api/status")]
    assert json.loads(requests[1].data) == {"csrfToken": "private-token"}
    output = capsys.readouterr()
    assert "private-token" not in output.out + output.err
    assert "v0002; 4/4" in output.out


@pytest.mark.parametrize("initial", ["ready", "running"])
def test_reuses_ready_or_in_progress_preparation_without_another_action(dashboard, initial):
    replies, requests = dashboard
    replies.append(status(initial))
    if initial == "running":
        replies.append(status("ready"))
    assert runtime.main([]) == 0
    assert all(r.get_method() == "GET" for r in requests)


@pytest.mark.parametrize("changes,message", [
    ({"running": True}, "Stop the episode"),
    ({"rendering": {"running": True}}, "Stop the episode"),
    ({"coordinator": {"restartRequired": True}}, "Restart the dashboard"),
])
def test_refuses_unsafe_preparation_before_posting(dashboard, capsys, changes, message):
    replies, requests = dashboard
    replies.append(status(**changes))
    assert runtime.main([]) == 1
    assert message in capsys.readouterr().err
    assert len(requests) == 1


@pytest.mark.parametrize("outcome,message", [
    (status("failed"), "construction inputs unavailable"),
    (status("ready", budget=8), "accounting changed"),
    (status("ready", pinnedRuntime=False), "current, pinned, stopped"),
])
def test_reports_server_failure_or_invalid_completion(dashboard, capsys, outcome, message):
    replies, _ = dashboard
    replies.extend([status("running"), outcome])
    assert runtime.main([]) == 1
    assert message in capsys.readouterr().err


def test_wait_timeout_does_not_cancel_or_restart_server_preparation(dashboard, monkeypatch, capsys):
    replies, requests = dashboard
    replies.append(status("running"))
    clock = iter([0, 0, 2, 2])
    monkeypatch.setattr(runtime.time, "monotonic", lambda: next(clock))
    assert runtime.main(["--timeout", "1"]) == 1
    assert "server may still be preparing" in capsys.readouterr().err
    assert len(requests) == 1


@pytest.mark.parametrize("error,message", [
    (runtime.urllib.error.URLError("connection refused"), "sh scripts/dashboard.sh"),
    (runtime.urllib.error.HTTPError(
        "http://127.0.0.1:8788/api/upgrade", 409, "Conflict", {},
        io.BytesIO(b'{"error":"Preparation is already running."}')), "Preparation is already running"),
])
def test_reports_connection_and_action_failures(monkeypatch, capsys, error, message):
    def unavailable(*args, **kwargs):
        raise error

    monkeypatch.setattr(runtime.urllib.request, "urlopen", unavailable)
    assert runtime.main([]) == 1
    assert message in capsys.readouterr().err
