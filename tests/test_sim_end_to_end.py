"""End-to-end test of the MCP server against a fake robot (tests/fakes), over real MCP stdio."""
import asyncio, json, os, pathlib, shutil, socket, sys, threading
import pytest

ROOT = pathlib.Path(__file__).resolve().parent.parent
FAKES = ROOT / "tests" / "fakes"


_SOCK = None


def _listener():
    global _SOCK
    if _SOCK is not None:
        return _SOCK
    s = socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("127.0.0.1", 29999))
    except OSError:
        return None
    s.listen(50)
    def run():
        while True:
            try:
                c, _ = s.accept(); c.close()
            except OSError:
                return
    threading.Thread(target=run, daemon=True).start()
    _SOCK = s
    return s


async def _session(tmp, remote="1", force="0"):
    from mcp import ClientSession, StdioServerParameters
    from mcp.client.stdio import stdio_client
    env = dict(os.environ, UR_HOST="127.0.0.1", FAKE_REMOTE=remote, FAKE_FORCE=force,
               PYTHONPATH=os.pathsep.join([str(FAKES), str(ROOT)]),
               UR_CELL_FILE=str(tmp / "cell.json"), UR_POSES_FILE=str(tmp / "poses.json"))
    p = StdioServerParameters(command=sys.executable, args=[str(ROOT / "ur_mcp_server.py")], env=env, cwd=str(tmp))
    out = {}
    async with stdio_client(p) as (r, w):
        async with ClientSession(r, w) as s:
            await s.initialize()
            call = lambda n, a={}: s.call_tool(n, a)
            j = lambda res: json.loads(res.content[0].text)
            out["tools"] = [t.name for t in (await s.list_tools()).tools]
            out["save"] = j(await call("save_pose", {"name": "home"}))
            out["too_far"] = j(await call("plan_move", {"dz_mm": -150}))
            pl = j(await call("plan_move", {"frame": "base", "dz_mm": 40, "speed_mm_s": 40}))
            out["exec"] = j(await call("execute_plan", {"plan_id": pl["plan_id"]}))
            out["reuse"] = j(await call("execute_plan", {"plan_id": pl["plan_id"]}))
            pl = j(await call("plan_move_to_pose", {"name": "home"}))
            out["home"] = j(await call("execute_plan", {"plan_id": pl["plan_id"]})) if pl.get("ok") else pl
    return out


@pytest.fixture
def tmpcell(tmp_path):
    cell = json.loads((ROOT / "config" / "cell.example.json").read_text())
    cell["directions_base"].update({"up": [0, 0, 1], "down": [0, 0, -1]})
    (tmp_path / "cell.json").write_text(json.dumps(cell))
    return tmp_path


def test_plan_approve_execute_cycle(tmpcell):
    if _listener() is None:
        pytest.skip("port 29999 busy")
    o = asyncio.run(_session(tmpcell))
    assert {"get_status", "read_force", "plan_move", "execute_plan", "touch_test"} <= set(o["tools"])
    assert o["save"]["ok"]
    assert not o["too_far"]["ok"]
    assert o["exec"]["ok"] and o["exec"]["error_to_target_mm"] < 0.5
    assert not o["reuse"]["ok"]
    assert o["home"]["ok"]


def test_local_mode_and_force_stop(tmpcell):
    if _listener() is None:
        pytest.skip("port 29999 busy")
    o = asyncio.run(_session(tmpcell, remote="0"))
    assert not o["exec"]["ok"] and "Local mode" in o["exec"]["reason"]
    o = asyncio.run(_session(tmpcell, remote="1", force="1"))
    assert not o["exec"]["ok"] and "unexpected force" in o["exec"]["result"]
