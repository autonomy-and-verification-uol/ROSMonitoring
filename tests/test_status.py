import json
from io import BytesIO
import shutil
import subprocess
from unittest.mock import Mock

import pytest

from rosmonitoring.config import parse_config
from rosmonitoring.cli import main
from rosmonitoring.generator import render_monitor_source
from rosmonitoring.status import HTML, dashboard_payload, read_jsonl_tail, read_status


@pytest.mark.parametrize("route", ["/", "/api/status", "/api/dashboard?refresh=1"])
def test_standalone_dashboard_cli_http_responses(tmp_path, monkeypatch, route):
    log = tmp_path / "status.jsonl"
    events = tmp_path / "action.jsonl"
    events.write_text('{"action":"count","goal_id":"abc","result":{"n":3},"time":2}\n')
    log.write_text(json.dumps({"monitor": "m", "status": "started", "log_path": str(events)}) +
                   '\n{"monitor":"m","status":"event","interface":"/count","verdict":false}\n')
    server = Mock()
    monkeypatch.setattr("rosmonitoring.status.ThreadingHTTPServer", server)
    assert main(["status", "--status-log", str(log), "--port", "9876"]) == 0
    address, handler_type = server.call_args.args
    assert address == ("127.0.0.1", 9876)
    server.return_value.serve_forever.assert_called_once()
    handler = handler_type.__new__(handler_type)
    handler.wfile = BytesIO()
    handler.path = route
    handler.send_response, handler.send_header, handler.end_headers = Mock(), Mock(), Mock()
    handler.do_GET()
    body = handler.wfile.getvalue()
    handler.send_response.assert_called_once_with(200)
    handler.send_header.assert_any_call("Content-Length", str(len(body)))
    handler.end_headers.assert_called_once()
    if route == "/":
        assert body.decode() == HTML
    elif route == "/api/status":
        assert json.loads(body)["violations"] == 1
    else:
        assert json.loads(body)["recent_events"][0]["goal_id"] == "abc"


def test_read_status_aggregates_events(tmp_path):
    log = tmp_path / "status.jsonl"
    rows = [
        {"monitor": "m0", "status": "started", "time": 1.0},
        {"monitor": "m0", "status": "event", "time": 2.0, "interface": "/a", "verdict": True},
        {"monitor": "m0", "status": "event", "time": 3.0, "interface": "/a", "verdict": False},
    ]
    log.write_text("\n".join(json.dumps(row) for row in rows), encoding="utf-8")

    status = read_status(log)
    assert status["events"] == 2
    assert status["violations"] == 1
    assert status["monitors"]["m0"]["interfaces"]["/a"] == 2


def test_read_status_tolerates_missing_and_corrupt_logs(tmp_path):
    missing = tmp_path / "missing.jsonl"
    assert read_status(missing) == {"monitors": {}, "events": 0, "violations": 0}

    log = tmp_path / "status.jsonl"
    log.write_text(
        "\n".join(
            [
                "{not-json",
                json.dumps({"monitor": "m0", "status": "event", "interface": "/a", "verdict": False}),
                "",
            ]
        ),
        encoding="utf-8",
    )
    assert read_status(log)["violations"] == 1


def test_read_jsonl_tail_skips_bad_rows_and_limits_results(tmp_path):
    log = tmp_path / "events.jsonl"
    log.write_text(
        "\n".join(
            [
                json.dumps({"seq": 1}),
                "bad-json",
                json.dumps({"seq": 2}),
                json.dumps({"seq": 3}),
            ]
        ),
        encoding="utf-8",
    )

    assert read_jsonl_tail(log, limit=2) == [{"seq": 2}, {"seq": 3}]


def test_dashboard_payload_combines_status_events_and_config(tmp_path):
    status_log = tmp_path / "status.jsonl"
    event_log = tmp_path / "monitor.jsonl"
    status_log.write_text(
        json.dumps({"monitor": "m0", "status": "event", "interface": "/topic", "verdict": True}) + "\n",
        encoding="utf-8",
    )
    event_log.write_text(json.dumps({"topic": "topic", "data": "ok"}) + "\n", encoding="utf-8")

    payload = dashboard_payload(
        status_log,
        event_log_path=event_log,
        monitor_config={"id": "m0", "interfaces": [{"name": "/topic"}]},
    )

    assert payload["status"]["events"] == 1
    assert payload["recent_events"] == [{"topic": "topic", "data": "ok", "_monitor": "m0"}]
    assert payload["monitor_config"]["id"] == "m0"


def test_dashboard_payload_collects_event_logs_advertised_by_multiple_monitors(tmp_path):
    status_log = tmp_path / "status.jsonl"
    m0_log = tmp_path / "m0.jsonl"
    m1_log = tmp_path / "m1.jsonl"
    status_log.write_text(
        "\n".join(
            [
                json.dumps({"monitor": "m0", "status": "started", "log_path": str(m0_log), "interfaces": [{"name": "/a"}]}),
                json.dumps({"monitor": "m1", "status": "started", "log_path": str(m1_log), "interfaces": [{"name": "/s"}]}),
            ]
        ),
        encoding="utf-8",
    )
    m0_log.write_text(json.dumps({"topic": "a", "time": 1.0}) + "\n", encoding="utf-8")
    m1_log.write_text(json.dumps({"service": "s", "time": 2.0, "request": {"x": 1}}) + "\n", encoding="utf-8")

    payload = dashboard_payload(status_log)

    assert payload["event_logs"] == {"m0": str(m0_log), "m1": str(m1_log)}
    assert payload["monitor_configs"]["m0"]["interfaces"] == [{"name": "/a"}]
    assert payload["monitor_configs"]["m1"]["interfaces"] == [{"name": "/s"}]
    assert payload["recent_events_by_monitor"]["m0"] == [{"topic": "a", "time": 1.0, "_monitor": "m0"}]
    assert payload["recent_events_by_monitor"]["m1"] == [
        {"service": "s", "time": 2.0, "request": {"x": 1}, "_monitor": "m1"}
    ]
    assert [event["_monitor"] for event in payload["recent_events"]] == ["m0", "m1"]


def test_dashboard_payload_limits_and_orders_large_multi_monitor_event_sets(tmp_path):
    status_log = tmp_path / "status.jsonl"
    monitor_logs = {}
    status_rows = []
    for monitor_index in range(3):
        monitor = f"m{monitor_index}"
        event_log = tmp_path / f"{monitor}.jsonl"
        monitor_logs[monitor] = event_log
        status_rows.append(
            {
                "monitor": monitor,
                "status": "started",
                "log_path": str(event_log),
                "interfaces": [{"name": f"/topic_{monitor_index}", "kind": "topic"}],
            }
        )
        rows = []
        for event_index in range(90):
            rows.append(
                json.dumps(
                    {
                        "topic": f"topic_{monitor_index}",
                        "time": monitor_index * 1000 + event_index,
                        "data": f"{monitor}-{event_index}",
                    }
                )
            )
        event_log.write_text("\n".join(rows) + "\n", encoding="utf-8")
    status_log.write_text("\n".join(json.dumps(row) for row in status_rows), encoding="utf-8")

    payload = dashboard_payload(status_log)

    assert set(payload["event_logs"]) == {"m0", "m1", "m2"}
    assert len(payload["recent_events_by_monitor"]["m0"]) == 90
    assert len(payload["recent_events"]) == 200
    assert payload["recent_events"][0]["time"] == 70
    assert payload["recent_events"][-1]["time"] == 2089
    assert payload["recent_events"][-1]["_monitor"] == "m2"


def test_read_status_stress_counts_many_monitors_interfaces_and_violations(tmp_path):
    status_log = tmp_path / "status.jsonl"
    rows = []
    expected_violations = 0
    for monitor_index in range(5):
        rows.append({"monitor": f"m{monitor_index}", "status": "started", "time": monitor_index})
        for event_index in range(80):
            verdict = event_index % 7 != 0
            if not verdict:
                expected_violations += 1
            rows.append(
                {
                    "monitor": f"m{monitor_index}",
                    "status": "event",
                    "interface": f"/iface_{event_index % 4}",
                    "time": monitor_index * 1000 + event_index,
                    "verdict": verdict,
                }
            )
    status_log.write_text("\n".join(json.dumps(row) for row in rows), encoding="utf-8")

    status = read_status(status_log)

    assert status["events"] == 400
    assert status["violations"] == expected_violations
    assert set(status["monitors"]) == {f"m{index}" for index in range(5)}
    for monitor in status["monitors"].values():
        assert monitor["events"] == 80
        assert sum(monitor["interfaces"].values()) == 80


@pytest.mark.parametrize("version", ["ros1", "ros2"])
def test_long_action_trace_keeps_both_dashboards_and_monitor_metadata_in_sync(tmp_path, version):
    log = tmp_path / "status.jsonl"
    first, second = tmp_path / "a.jsonl", tmp_path / "b.jsonl"
    config = parse_config({"monitors": [{
        "id": "proxy", "log": str(first), "status": {"log": str(log)},
        "actions": [{"name": "count", "type": "demo.action.Count" if version == "ros2" else "demo.msg.CountAction"}],
    }]})
    module = {"__name__": "generated_monitor"}
    exec(render_monitor_source(config.monitors[0], version), module)
    starts = [
        {"monitor": "logger", "status": "started", "log_path": "obsolete.jsonl"},
        {"monitor": "logger", "status": "started", "log_path": str(second),
         "interfaces": [{"kind": "topic", "name": "/count"}]},
        {"monitor": "proxy", "status": "started", "log_path": str(first), "interfaces": module["INTERFACES"]},
    ]
    events = [{"action": "count", "feedback": {"n": n}, "time": n, "goal_id": "id"} for n in range(501)]
    rows = [{"monitor": "proxy", "status": "event", "event": event, "verdict": True} for event in events]
    log.write_text("null\n" + "\n".join(map(json.dumps, starts + rows)) + '\n{"monitor":')
    first.write_text("\n".join(map(json.dumps, events)) + "\n[]\n")
    second.write_text('{"topic":"count","data":"hello","time":502}\n')
    standalone = dashboard_payload(log)
    embedded = module["dashboard_payload"]()
    for data in (standalone, embedded):
        assert data["event_logs"] == {"proxy": str(first), "logger": str(second)}
        assert data["status"]["events"] == 501
        assert data["recent_status"] == rows[-200:]
        assert data["monitor_configs"]["logger"]["interfaces"][0]["kind"] == "topic"
        assert data["monitor_configs"]["proxy"]["interfaces"][0]["kind"] == "action"
        assert len(data["recent_events"]) == 200
        assert data["recent_events"][-1]["data"] == "hello"
        assert data["recent_events_by_monitor"]["proxy"][0]["feedback"]["n"] == 301
    assert read_jsonl_tail(first, limit=0) == []
    assert embedded["recent_events"] == standalone["recent_events"]


@pytest.mark.skipif(shutil.which("node") is None, reason="Node.js is required to exercise the dashboard JavaScript")
def test_dashboard_renders_action_phases_and_routes_same_name_interfaces():
    script = HTML.split("<script>")[1].split("</script>")[0]
    # Provide the DOM and fetch hooks used by the actual dashboard script.
    harness = """
    const assert = require('node:assert/strict');
    const nodes = {};
    const document = {
      getElementById: name => nodes[name] ??= {value:"", addEventListener() {}},
      querySelectorAll: () => []
    };
    const fetch = () => new Promise(() => {});
    const setInterval = () => {};
    """
    checks = """
    const base = {name:'/count', remapped_name:'/count_mon', intercepting:true, action:'filter'};
    const interfaces = ['topic','service','action'].map(kind => ({...base, kind}));
    const data = {status:{monitors:{}}, monitor_configs:{counter:{interfaces}}, recent_status:[], recent_events:[]};
    const sample = {monitor:'counter', status:'event', interface:'/count', kind:'action', verdict:false};
    for (const phase of ['goal','goal_response','feedback','status','cancel','cancel_response','result']) {
      const request = phase === 'goal' || phase === 'cancel';
      const event = {action:'count', time:1, goal_id:'', [phase]:phase === 'status' ? 0 : {value:'<test>'}};
      const row = {...sample, direction:phase, payload:event[phase], event, communication_allowed:true};
      assert.equal(eventKey(event), 'count');
      assert.equal(eventDirection(event), phase);
      assert.deepEqual(eventPayload(event), row.payload);
      assert.equal(observedEndpoint(data,row), request ? '/count_mon' : '/count');
      assert.equal(forwardedEndpoint(data,row), request ? '/count' : '/count_mon');
      data.recent_status.push(row);
      data.recent_events.push(event);
    }
    assert.equal(forwardedEndpoint(data,{...sample, direction:'goal', blocked:true}), '');
    const topic = {...sample, kind:'topic', direction:'message', communication_allowed:true};
    interfaces[0].subscribers = ['listener'];
    assert.equal(observedEndpoint(data,topic), '/count');
    assert.equal(forwardedEndpoint(data,topic), '/count_mon');
    interfaces[0].publishers = ['talker'];
    assert.equal(observedEndpoint(data,topic), '/count_mon');
    assert.equal(forwardedEndpoint(data,topic), '/count');
    assert.equal(forwardedEndpoint(data,{...sample,kind:'service',direction:'response'}), '/count_mon');
    render(data);
    assert(nodes.eventsBody.innerHTML.includes('&lt;test&gt;'));
    assert(!nodes.eventsBody.innerHTML.includes('<test>'));
    assert(nodes.sequenceBody.innerHTML.includes('forward cancel'));
    assert(nodes.sequenceBody.innerHTML.includes('forward result'));
    const request = {action_name:'/count', service:'/count/_action/get_result',
                     event_kind:'get_result_request', request:{goal_id:{uuid:[1]}}};
    const result = {...sample, communication_allowed:true, direction:'result_request', event:request};
    assert.equal(eventDirection(request), 'get_result_request');
    assert.equal(observedEndpoint(data,result), '/count_mon');
    assert.equal(forwardedEndpoint(data,result), '/count');
    interfaces[2].clients = ['driver'];
    assert.equal(observedEndpoint(data,result), request.service + '_mon');
    assert.equal(forwardedEndpoint(data,result), request.service);
    result.event = {...request, event_kind:'get_result_response'};
    assert.equal(observedEndpoint(data,result), request.service);
    assert.equal(forwardedEndpoint(data,result), request.service + '_mon');
    assert.equal(forwardedEndpoint(data,{...result, communication_allowed:false}), '');
    result.event = {action_name:'/count', topic:'/count/_action/status', event_kind:'status', status_list:[]};
    assert.equal(forwardedEndpoint(data,result), '');
    interfaces[2].servers = ['robot'];
    assert.equal(observedEndpoint(data,result), '/count/_action/status_mon');
    assert.equal(forwardedEndpoint(data,result), '/count/_action/status');
    """
    subprocess.run(["node"], input=harness + script + checks, text=True, check=True, timeout=10)


def test_dashboard_html_shows_payload_separately_from_raw_json():
    assert "monitorSelect" in HTML
    assert "All monitors" in HTML
    assert "Statistics" in HTML
    assert "Sequence" in HTML
    assert "Observed Sequence" in HTML
    assert "function eventPayload" in HTML
    assert "function renderStatistics" in HTML
    assert "function renderSequence" in HTML
    assert "function observedEndpoint" in HTML
    assert "function forwardedEndpoint" in HTML
    assert "Event Timeline" in HTML
    assert "Events by Monitor" in HTML
    assert "forwarded by filter/proxy" in HTML
    assert "negative verdict or blocked event" in HTML
    assert "logged violation" in HTML
    assert "function decisionLabel" in HTML
    assert "verdict ${esc(shortLabel" in HTML
    assert "forward ${esc(direction)}" in HTML
    assert "Raw Event" in HTML
    assert "Oracle Verdict" in HTML
    assert "Payload" in HTML
