"""Admittance hand-guiding endpoints (see app/admittance.py).

The powered arm follows a detected push and returns to the starting pose
after release. The controller estimates the push from the signed servo load
and a gravity model.
"""
from __future__ import annotations

from fastapi import APIRouter

from ..manager import get_manager
from ..models import ActionResult, AdmittanceConfig, AdmittanceStart

router = APIRouter(prefix="/api/admittance", tags=["admittance"])


@router.get("/status")
def status():
    """Live per-joint torques, gains and session state.

    Usable with no session running — that is the point of the monitor view: the
    tau_ext column tells you whether the model and the sign convention agree
    with a real hand on the real arm before any motion is enabled.
    """
    return get_manager().admittance.status()


@router.post("/config", response_model=ActionResult)
def configure(cfg: AdmittanceConfig):
    return get_manager().admittance.configure(cfg)


@router.post("/start", response_model=ActionResult)
async def start(req: AdmittanceStart):
    """Begin a session. Returns immediately; poll /status for the live numbers.

    MUST be async: the runner schedules its control loop with
    asyncio.create_task, and a plain `def` handler is dispatched to a threadpool
    where there is no running event loop to schedule onto. The failure is
    invisible until the servos are on, because every guard that returns early
    (estop, torque off, another task running) does so BEFORE the create_task —
    so the endpoint answers 200 while powered down and 500 only once it would
    actually have run.
    """
    return get_manager().admittance.start(dry_run=req.dry_run, record=req.record)


@router.post("/stop", response_model=ActionResult)
def stop():
    return get_manager().admittance.stop()


@router.post("/baseline/capture", response_model=ActionResult)
async def capture_baseline():
    return await get_manager().admittance.capture_unloaded_pose()
