"""Run the opt-in hand lab using the existing capture and fitting tools."""
from __future__ import annotations

import asyncio
from collections import deque
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
from typing import Literal
from urllib.error import HTTPError, URLError
from urllib.request import urlopen, Request as CameraRequest

from fastapi import APIRouter, HTTPException, Request, Response
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

from ..manager import get_manager
from ..hardware import HAND_MOTORS

router = APIRouter(prefix="/api/hand-experiment", tags=["hand-experiment"])
TOOLS = Path(__file__).resolve().parents[3] / "test" / "hand_identification"
RUNS = TOOLS / "runs"
MODEL = "desk_live_model.json"


class StartRequest(BaseModel):
    action: Literal["placement", "trial", "learn"]
    setup: str | None = None
    run: str | None = None
    finger: Literal["all", "thumb", "index", "middle", "ring", "pinky"] = "all"
    mode: Literal["all", "coupled", "single"] = "all"
    repeats: int = Field(4, ge=3)
    max_load: float | None = Field(None, gt=0, le=1000)


def local_name(name):
    if not name or not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]*", name):
        raise HTTPException(400, "실험 이름이 올바르지 않다.")
    path = RUNS / name
    if path.is_symlink():
        raise HTTPException(400, "실험 이름이 올바르지 않다.")
    return path


def protocols(run):
    return [run / "protocol.json"] if (run / "protocol.json").is_file() else list(run.glob("*/protocol.json"))


def setup_info(path):
    if path.suffix != ".json" or not path.is_file() or path.is_symlink():
        return None
    try:
        view = json.loads(path.read_text())["views"]["A"]
        camera = view["camera_setup"]
        if not {"body_rvec", "body_translation_m", "workspace_px"} <= view.keys():
            return None
        return {"id": path.name, "pose_source": camera.get("pose_source"),
                "distance_m": camera["distance_m"], "rmse_mm": camera.get("palm_rmse_mm")}
    except (OSError, ValueError, TypeError, KeyError, AttributeError):
        return None


class Job:
    def __init__(self, action, run=None):
        self.action = self.phase = action
        self.run = run
        self.logs = deque(maxlen=60)
        self.status = "running"
        self.port = None
        self.process = None
        self.task = None
        self.stopping = False
        self.id = str(time.time_ns())

    async def command(self, tool, *arguments):
        options = ({"start_new_session": True} if os.name == "posix" else
                   {"creationflags": subprocess.CREATE_NEW_PROCESS_GROUP})
        self.process = await asyncio.create_subprocess_exec(
            sys.executable, "-u", str(TOOLS / tool), *map(str, arguments),
            cwd=TOOLS, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT, **options)
        if self.stopping:
            self.interrupt()
        async for line in self.process.stdout:
            line = line.decode(errors="replace").strip()
            if line == "DESK_STAGE training":
                self.phase = "learn"
            elif self.action == "placement" and (match := re.fullmatch(
                    r"Open http://127\.0\.0\.1:(\d+) on the camera host\.", line)):
                self.port = int(match[1])
            elif line:
                self.logs.append(line)
        return await self.process.wait()

    async def run_job(self, tool, args):
        try:
            code = await self.command(tool, *args)
            if self.action == "trial" and self.phase == "learn" and not self.stopping:
                if code:
                    self.logs.append("학습 가능한 시험의 결과를 모은다.")
                code = await self.command("desk_model.py", self.run)
            self.status = "stopped" if self.stopping else "done" if code == 0 else "failed"
        except (OSError, ValueError) as exc:
            self.logs.append(str(exc))
            self.status = "failed"
        finally:
            self.port = None
            if self.status == "running":
                self.status = "failed"

    def interrupt(self, force=False):
        process = self.process
        if process is None or process.returncode is not None:
            return
        try:
            if os.name == "posix":
                os.killpg(process.pid, signal.SIGKILL if force else signal.SIGINT)
            elif force:
                process.kill()
            else:
                process.send_signal(signal.CTRL_BREAK_EVENT)
        except ProcessLookupError:
            pass

    async def stop(self):
        if self.status != "running":
            return
        self.stopping = True
        self.interrupt()
        try:
            await asyncio.wait_for(asyncio.shield(self.task), 10.)
        except TimeoutError:
            self.interrupt(force=True)
            await self.task


active: Job | None = None


async def stop_work():
    if active is not None:
        await active.stop()


def same_origin(request):
    if request.headers.get("sec-fetch-site", "same-origin") not in ("same-origin", "none"):
        raise HTTPException(403, "Desk 화면에서 실험을 실행한다.")


@router.get("/status")
async def status():
    paths = sorted((p for p in RUNS.iterdir() if not p.is_symlink()),
                   key=lambda p: p.stat().st_mtime, reverse=True) if RUNS.is_dir() else []
    setups = [info for p in paths if (info := setup_info(p))]
    runs = []
    for path in paths:
        if path.is_dir() and (saved := protocols(path)):
            runs.append({"id": path.name, "model": (path / MODEL).is_file(),
                         "observations": any((p.parent / "observations.json").is_file() for p in saved)})
    job = active
    manager = get_manager()
    calibration = manager._calibration_snapshot()
    return {"setups": setups, "runs": runs, "calibration": calibration,
            "home": {motor.name: manager.spec(motor.name).home for motor in HAND_MOTORS},
            "job": {"id": job.id, "phase": job.phase, "action": job.action,
                    "status": "stopping" if job.stopping and job.status == "running" else job.status,
                    "run": job.run.name if job.run else None, "camera": bool(job.port),
                    "logs": list(job.logs)} if job else None}


@router.post("/start")
async def start(body: StartRequest, request: Request):
    global active
    same_origin(request)
    if active and active.status == "running":
        raise HTTPException(409, "이미 실행 중인 손 실험이 있다.")
    RUNS.mkdir(parents=True, exist_ok=True)
    stamp = time.time_ns()
    run = None
    if body.action == "placement":
        tool = "placement.py"
        args = (RUNS / f"placement_{stamp}.json", "--port", 0)
    elif body.action == "trial":
        setup = local_name(body.setup)
        if not setup_info(setup):
            raise HTTPException(400, "먼저 카메라 배치를 저장한다.")
        snapshot = get_manager().latest
        if (snapshot is None or snapshot.status.mode != "serial" or not snapshot.status.servo_enabled
                or snapshot.status.estop or not snapshot.status.connected or not snapshot.status.hand_online):
            raise HTTPException(409, "Serial 모드에서 손 전원을 연결하고 Servo Enable을 누른다.")
        run = RUNS / f"desk_{body.finger}_{stamp}"
        server = request.scope.get("server") or ("127.0.0.1", 8000)
        tool = "hardware_trial.py"
        args = (run, "--execute", "--setup", setup, "--finger", body.finger, "--mode", body.mode,
                "--repeats", body.repeats, "--backend", f"http://127.0.0.1:{server[1]}")
        if body.max_load is not None:
            args += ("--max-load", body.max_load)
    else:
        run = local_name(body.run)
        if not any((p.parent / "observations.json").is_file() for p in protocols(run)):
            raise HTTPException(400, "관절 관측값이 있는 기록을 선택한다.")
        tool, args = "desk_model.py", (run, "--refit")
    active = Job(body.action, run)
    active.task = asyncio.create_task(active.run_job(tool, args))
    return {"id": active.id}


@router.post("/stop")
async def stop(request: Request):
    same_origin(request)
    await stop_work()
    return {"ok": True}


@router.get("/model/{run}")
async def model(run: str):
    path = local_name(run) / MODEL
    if not path.is_file() or path.is_symlink():
        raise HTTPException(404, "적용할 학습 모델이 없다.")
    return FileResponse(path, media_type="application/json", headers={"Cache-Control": "no-store"})


@router.get("/replay/{run}/{index}")
async def replay(run: str, index: int):
    root = local_name(run)
    catalog = root / MODEL
    try:
        if index < 0 or catalog.is_symlink():
            raise ValueError
        entry = json.loads(catalog.read_text())["replays"][index]
        path = (root / entry["path"]).resolve()
        if not path.is_relative_to(root.resolve()) or path.name not in {
            "desk_replay_load.json", "desk_replay_whole_hand.json"
        }:
            raise ValueError
        if not path.is_file():
            raise ValueError
    except (ValueError, IndexError, KeyError, TypeError, OSError):
        raise HTTPException(404, "재생 기록을 찾을 수 없다.") from None
    return FileResponse(path, media_type="application/json")


def preview_response(port, resource, data):
    req = CameraRequest(f"http://127.0.0.1:{port}/{resource}", data=data,
                        headers={"Content-Type": "application/json"})
    try:
        with urlopen(req, timeout=1.) as reply:
            return Response(reply.read(), status_code=reply.status, media_type=reply.headers["Content-Type"],
                            headers={"Cache-Control": "no-store"})
    except HTTPError as exc:
        return Response(status_code=exc.code)
    except (URLError, TimeoutError):
        return Response(status_code=503)


@router.get("/camera/")
@router.api_route("/camera/{resource}", methods=["GET", "POST"])
async def preview(request: Request, resource: str = ""):
    same_origin(request)
    allowed = ("", "state", "frame.jpg") if request.method == "GET" else ("adjust", "save", "save-outline")
    if resource not in allowed:
        raise HTTPException(404)
    port = active.port if active else None
    if not port:
        raise HTTPException(503, "카메라 배치 화면을 준비 중이다.")
    data = await request.body() if resource == "adjust" else b"" if request.method == "POST" else None
    if data is not None and len(data) > 1024:
        raise HTTPException(413)
    return await asyncio.to_thread(preview_response, port, resource, data)
