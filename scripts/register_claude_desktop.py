"""Register the ur-agent-control MCP server in Claude Desktop's config.

QUIT Claude Desktop completely first (tray / menu bar icon -> Quit): the app may
rewrite its config while running. Then, from the repo folder:

  Windows:      .venv\\Scripts\\python.exe scripts\\register_claude_desktop.py --host 192.168.x.x
  macOS/Linux:  .venv/bin/python scripts/register_claude_desktop.py --host 192.168.x.x

The server is started with THIS Python (the project's .venv), not via `uv run`,
so Claude Desktop needs no network access or package sync at startup.
If several config files are found, pass --config with the right one: in Claude
Desktop, Settings > Developer > Edit Config opens the folder of the file it uses.
"""
import argparse, datetime, glob, json, os, pathlib, shutil, sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
SERVER = ROOT / "ur_mcp_server.py"


def candidates():
    home = pathlib.Path.home()
    c = []
    if sys.platform.startswith("win"):
        appdata, local = os.environ.get("APPDATA", ""), os.environ.get("LOCALAPPDATA", "")
        c.append(pathlib.Path(appdata) / "Claude" / "claude_desktop_config.json")
        c += [pathlib.Path(p) for p in glob.glob(os.path.join(local, "Claude-Data", "*", "claude_desktop_config.json"))]
        c += [pathlib.Path(p) for p in glob.glob(os.path.join(local, "Packages", "Claude_*", "LocalCache", "Roaming", "Claude", "claude_desktop_config.json"))]
    elif sys.platform == "darwin":
        c.append(home / "Library" / "Application Support" / "Claude" / "claude_desktop_config.json")
    else:
        c.append(home / ".config" / "Claude" / "claude_desktop_config.json")
    return [p for p in c if p.exists()]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", required=True, help="robot IP (or 127.0.0.1 for URSim)")
    ap.add_argument("--name", default="ur-robot", help="server key in the config")
    ap.add_argument("--config", help="path to claude_desktop_config.json")
    a = ap.parse_args()

    if a.config:
        cfg = pathlib.Path(a.config)
    else:
        found = candidates()
        if len(found) == 1:
            cfg = found[0]
        elif not found:
            sys.exit("No claude_desktop_config.json found. In Claude Desktop open Settings > Developer > "
                     "Edit Config once (creates the file), then re-run, or pass --config.")
        else:
            print("Several Claude Desktop config files found:")
            for p in found:
                print("  ", p)
            sys.exit("Pass the right one with --config (Settings > Developer > Edit Config shows which).")

    raw = cfg.read_text(encoding="utf-8-sig") if cfg.exists() else ""
    data = json.loads(raw) if raw.strip() else {}
    if cfg.exists():
        shutil.copy2(cfg, cfg.with_name(cfg.name + ".bak-" + datetime.datetime.now().strftime("%Y%m%d-%H%M%S")))
    data.setdefault("mcpServers", {})[a.name] = {
        "command": sys.executable,
        "args": [str(SERVER)],
        "env": {"UR_HOST": a.host},
    }
    cfg.write_text(json.dumps(data, indent=2, ensure_ascii=False), encoding="utf-8")
    print("Config:", cfg)
    print("MCP servers now:", ", ".join(data["mcpServers"]))
    print(f"'{a.name}' -> {sys.executable} {SERVER}  (UR_HOST={a.host})")
    print("Start Claude Desktop and check Settings > Developer.")


if __name__ == "__main__":
    main()
