"""Local tournament portal, durable evaluation queue and isolated worker."""
import argparse
import contextlib
import fcntl
import hashlib
import hmac
import html
import json
import os
from pathlib import Path
import re
import secrets
import sqlite3
import statistics
import time
import uuid
from urllib.parse import parse_qs
from wsgiref.simple_server import make_server

from challenge import TASKS, run
from scenario import HIGH_SCORE
import unity_backend
from submission import built
from replay import render

STATE = Path(os.environ.get("ASV_STATE", "state")).resolve()
LIMIT = 65536


@contextlib.contextmanager
def database():
    STATE.mkdir(mode=0o700, parents=True, exist_ok=True)
    db = sqlite3.connect(STATE / "competition.sqlite", timeout=10)
    db.row_factory = sqlite3.Row
    try:
        with db:
            db.execute("CREATE TABLE IF NOT EXISTS teams (name TEXT PRIMARY KEY, token TEXT NOT NULL)")
            db.execute("""CREATE TABLE IF NOT EXISTS jobs (id TEXT PRIMARY KEY, team TEXT NOT NULL,
                       task TEXT NOT NULL, code TEXT NOT NULL, status TEXT NOT NULL,
                       created REAL NOT NULL, score REAL, detail TEXT, season TEXT NOT NULL)""")
            yield db
    finally:
        db.close()


def register(team):
    if not re.fullmatch(r"[\w.-]{1,48}", team):
        raise ValueError("team name must be 1–48 letters, digits, dots, underscores or dashes")
    token = secrets.token_urlsafe(32)
    with database() as db:
        db.execute("INSERT INTO teams VALUES (?,?)", (team, digest(token)))
    return token


def digest(token):
    return hashlib.sha256(token.encode()).hexdigest()


def seeds():
    result = tuple(map(int, os.environ.get("ASV_SEEDS", "1,2,3").split(",")))
    if len(set(result)) != len(result):
        raise ValueError("duplicate evaluation seeds")
    return result


def season():
    return digest("vrx-3.1.2-r1:" + repr(seeds()))[:16]


def events():
    unity = ["unity/" + t for t in unity_backend.TASKS] if os.access(unity_backend.player_path(), os.X_OK) else []
    return [*TASKS, *unity]


def submit(team, token, task, code):
    if task not in events() or not code.strip() or len(code.encode()) > LIMIT:
        raise ValueError("invalid task or empty/oversize source")
    with database() as db:
        db.execute("BEGIN IMMEDIATE")
        entry = db.execute("SELECT token FROM teams WHERE name=?", (team,)).fetchone()
        if not entry or not hmac.compare_digest(entry["token"], digest(token)):
            raise PermissionError("invalid team or token")
        pending = db.execute("SELECT count(*) FROM jobs WHERE team=? AND status IN ('queued','running')",
                             (team,)).fetchone()[0]
        if pending >= 3:
            raise ValueError("three submissions already pending")
        job = uuid.uuid4().hex
        db.execute("INSERT INTO jobs VALUES (?,?,?,?,'queued',?,NULL,NULL,?)",
                   (job, team, task, code, time.time(), season()))
        return job


def team_results(team, token):
    with database() as db:
        entry = db.execute("SELECT token FROM teams WHERE name=?", (team,)).fetchone()
        if not entry or not hmac.compare_digest(entry["token"], digest(token)):
            raise PermissionError("invalid team or token")
        rows = db.execute("""SELECT id,task,status,score,detail FROM jobs WHERE team=?
                          ORDER BY created DESC LIMIT 30""", (team,)).fetchall()
    return json.dumps([dict(row) for row in rows], ensure_ascii=False)


def team_replay(team, token, job, trial):
    entries = json.loads(team_results(team, token))
    if not any(r["id"] == job and r["status"] == "finished" for r in entries):
        raise ValueError("finished submission not found among the team's recent results")
    if os.environ.get("ASV_RELEASE_REPLAYS", "1") != "1":
        raise PermissionError("replays are closed for this tournament")
    # Keep the latest completed attempt for each seed after a worker restart.
    trials = {}
    for result in sorted((STATE/job).glob("*/result.json"), key=lambda p: p.stat().st_mtime_ns):
        trials[json.loads(result.read_text())["seed"]] = result.parent
    if not 1 <= trial <= len(trials):
        raise ValueError("invalid trial number")
    directory = sorted(trials.items())[trial-1][1]
    target = directory/"replay-v2.html"
    if not target.exists():
        temp = directory/f"{uuid.uuid4().hex}.html"
        render(directory/"replay.jsonl", temp)
        temp.replace(target)
    return target.read_text(encoding="utf-8")


def work_once():
    with database() as db:
        jobs = db.execute("""SELECT id FROM jobs WHERE status IN ('running','queued')
                          AND season=? ORDER BY created""", (season(),)).fetchall()
    for item in jobs:
        folder = STATE / item["id"]
        folder.mkdir(exist_ok=True)
        with (folder / "lock").open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                continue
            with database() as db:
                job = db.execute("SELECT * FROM jobs WHERE id=?", (item["id"],)).fetchone()
                if job["status"] not in ("queued", "running"):
                    continue
                db.execute("UPDATE jobs SET status='running' WHERE id=?", (job["id"],))
            try:
                source = folder / "policy.py"
                source.write_text(job["code"])
                source.chmod(0o644)
                scores = []
                with built(job["code"]) as image:
                    for seed in seeds():
                        attempt = folder / f"{seed}-{uuid.uuid4().hex}"
                        event = job["task"].split("/", 1)
                        backend, task = event if len(event) == 2 else ("vrx", event[0])
                        scores.append(run(source, task, seed, attempt, image=image, backend=backend)["score"])
                score, status, detail = statistics.mean(scores), "finished", None
            except Exception as exc:
                score, status, detail = None, "failed", type(exc).__name__ + ": " + str(exc)[:240]
            with database() as db:
                db.execute("UPDATE jobs SET status=?, score=?, detail=? WHERE id=?",
                           (status, score, detail, job["id"]))
            return True
    return False


def page():
    esc = lambda x: html.escape(str(x))
    with database() as db:
        boards = []
        for task in events():
            agg, order = ("MAX", "DESC") if task.split("/")[-1] in HIGH_SCORE else ("MIN", "ASC")
            rows = db.execute(f"""SELECT team, {agg}(score) AS best FROM jobs WHERE task=?
                              AND season=? AND status='finished' GROUP BY team ORDER BY best {order}, team""",
                              (task, season())).fetchall()
            entries = "".join(f"<li>{esc(r['team'])}　{r['best']:.3f}</li>" for r in rows)
            boards.append(f"<h3>{task}</h3><ol>{entries}</ol>")
        recent = db.execute("""SELECT id,team,task,status FROM jobs WHERE season=?
                            ORDER BY created DESC LIMIT 30""", (season(),))
        jobs = "".join(f"<tr><td>{r['id'][:10]}</td><td>{esc(r['team'])}</td><td>{r['task']}</td>"
                       f"<td>{r['status']}</td></tr>" for r in recent)
    options = "".join(f"<option>{task}</option>" for task in events())
    return f"""<!doctype html><html lang="ja"><meta charset="utf-8">
    <meta name="viewport" content="width=device-width,initial-scale=1"><title>ASV AI Challenge</title>
    <style>body{{font:1rem system-ui;max-width:58rem;margin:3rem auto;padding:0 1rem;color:#173646}}
    label,textarea{{display:block;margin:.7rem 0}}textarea{{width:95%}}td,th{{padding:.3rem .8rem;text-align:left}}
    button{{background:#145a71;color:white;padding:.55rem 1.5rem;border:0}}</style>
    <h1>ASV AI Challenge</h1><h2>競技コードの提出</h2><form method="post">
    <label>チーム <input name="team" required></label>
    <label>提出トークン <input type="password" name="token" required></label>
    <label>種目 <select name="task">{options}</select></label>
    <label>Python ファイル <input type="file" accept=".py,text/plain" id="source"></label>
    <label>Python ソース <textarea name="code" rows="10" required></textarea></label>
    <script>document.querySelector('#source').onchange=async e=>{{
    if(e.target.files.length) document.querySelector('textarea').value=await e.target.files[0].text()}}</script>
    <button>提出する</button></form><details><summary>自分の提出結果・エラーを確認</summary>
    <form method="post" action="/results"><label>チーム <input name="team" required></label>
    <label>提出トークン <input type="password" name="token" required></label><button>結果を開く</button>
    <label>リプレイの提出 ID <input name="job"></label><label>試行番号 <input type="number" min="1" name="trial" value="1"></label>
    <button formaction="/replay">リプレイを開く</button></form></details>
    <p><a href="https://github.com/IBO-ASV/asv_ai_challenge#readme">参加手順・種目別の採点規則</a></p>
    <h2>種目別ランキング</h2>{''.join(boards)}
    <h2>直近の提出</h2><table><tr><th>提出 ID</th><th>チーム</th><th>種目</th><th>状態</th></tr>{jobs}</table></html>"""


def app(env, start):
    status, content = "200 OK", ""
    try:
        if env["PATH_INFO"] in ("/results", "/replay") and env["REQUEST_METHOD"] == "POST":
            size = int(env.get("CONTENT_LENGTH") or 0)
            if not 0 < size <= 4096:
                raise ValueError("invalid request size")
            fields = parse_qs(env["wsgi.input"].read(size).decode(), max_num_fields=4)
            team, token = (fields.get(k, [""])[0] for k in ("team", "token"))
            mime = "application/json"
            if env["PATH_INFO"] == "/replay":
                data = team_replay(team, token, fields.get("job", [""])[0], int(fields.get("trial", ["1"])[0]))
                mime = "text/html; charset=utf-8"
            else:
                data = team_results(team, token)
            start(status, [("Content-Type", mime), ("Cache-Control", "no-store")])
            return [data.encode()]
        elif env["PATH_INFO"] != "/":
            status = "404 Not Found"
        elif env["REQUEST_METHOD"] == "GET":
            content = page()
        elif env["REQUEST_METHOD"] == "POST":
            size = int(env.get("CONTENT_LENGTH") or 0)
            if not 0 < size <= 3 * LIMIT + 1024:
                raise ValueError("invalid request size")
            form = parse_qs(env["wsgi.input"].read(size).decode(), max_num_fields=4)
            submit(*(form.get(k, [""])[0] for k in ("team", "token", "task", "code")))
            start("303 See Other", [("Location", "/")])
            return [b""]
        else:
            status = "405 Method Not Allowed"
    except (UnicodeError, ValueError, PermissionError) as exc:
        status = "403 Forbidden" if isinstance(exc, PermissionError) else "400 Bad Request"
        content = html.escape(str(exc))
    start(status, [("Content-Type", "text/html; charset=utf-8"), ("Cache-Control", "no-store")])
    return [content.encode()]


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    cmds = parser.add_subparsers(dest="cmd", required=True)
    cmds.add_parser("register").add_argument("team")
    cmds.add_parser("serve").add_argument("--port", type=int, default=8080)
    cmds.add_parser("worker").add_argument("--once", action="store_true")
    args = parser.parse_args()
    if args.cmd == "register":
        print(register(args.team))
    elif args.cmd == "serve":
        with make_server("127.0.0.1", args.port, app) as server:
            server.serve_forever()
    else:
        while True:
            worked = work_once()
            if args.once:
                break
            if not worked:
                time.sleep(2)

