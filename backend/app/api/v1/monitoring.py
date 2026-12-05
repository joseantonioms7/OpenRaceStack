"""
Real-Time Monitoring Router.
Exposes 20 Hz WebSocket telemetry streaming and emergency stop control.
"""

import logging
from typing import Any

from fastapi import APIRouter, WebSocket, WebSocketDisconnect
from pydantic import BaseModel

from ...core.redis import broker
from ...services.simulation_service import simulation_service

router = APIRouter(prefix="/monitoring", tags=["Real-Time Monitoring"])
logger = logging.getLogger(__name__)


class EStopPayload(BaseModel):
    active: bool


class ControllerSelectPayload(BaseModel):
    controller: str


class SimulationControlPayload(BaseModel):
    action: str  # "pause" | "resume"


@router.websocket("/ws")
async def websocket_telemetry_stream(websocket: WebSocket):
    """
    Subscribes client to real-time 20 Hz telemetry stream broadcast over Redis/In-Memory broker.
    """
    await websocket.accept()
    queue = await broker.subscribe("telemetry")
    logger.info("Client connected to telemetry WebSocket stream.")

    try:
        while True:
            # Pop next frame from broker queue and send to WebSocket client
            payload = await queue.get()
            await websocket.send_text(payload)
    except WebSocketDisconnect:
        logger.info("Client disconnected from telemetry WebSocket.")
    except Exception as e:
        logger.warning("WebSocket stream error: %s", e)
    finally:
        await broker.unsubscribe("telemetry", queue)


@router.get("/snapshot")
def get_current_telemetry_snapshot() -> dict[str, Any]:
    """Returns the most recent single telemetry frame."""
    if simulation_service.recent_frames:
        return simulation_service.recent_frames[-1]
    return simulation_service._step_simulation()


@router.post("/estop")
def trigger_emergency_stop(payload: EStopPayload) -> dict[str, Any]:
    """Actuates or releases vehicle Emergency Stop."""
    state = simulation_service.set_estop(payload.active)
    return {
        "status": "success",
        "estop_active": state,
        "message": "EMERGENCY STOP ACTUATED" if state else "E-Stop Released. Nominal Operations."
    }


@router.post("/reset-estop")
def reset_emergency_stop() -> dict[str, Any]:
    """Clears emergency stop and re-enables nominal autonomous guidance."""
    state = simulation_service.set_estop(False)
    return {
        "status": "success",
        "estop_active": state,
        "message": "Emergency stop cleared. Autonomous system ready."
    }


@router.get("/safety-events")
def get_safety_events() -> dict[str, Any]:
    """Returns log of safety interventions, disengagements, and boundary alarms."""
    events = simulation_service.get_safety_events()
    return {
        "total_events": len(events),
        "estop_active": simulation_service.estop_active,
        "events": events
    }


@router.get("/controllers")
def list_controllers() -> dict[str, Any]:
    """Lists available OpenRaceStack v2.0 tracking controllers and simulation state."""
    return {
        "active_controller": simulation_service.active_controller_name,
        "is_paused": simulation_service.is_paused,
        "controllers": [
            {"id": "mpc", "name": "Kinematic MPC (Default)", "category": "Optimal Control"},
            {"id": "frenet_mpc", "name": "Frenet-Frame MPC (QP)", "category": "Optimal Control"},
            {"id": "adaptive_mpc", "name": "Adaptive MPC (Online Friction)", "category": "Adaptive Control"},
            {"id": "nmpc", "name": "Nonlinear MPC (SLSQP)", "category": "Optimal Control"},
            {"id": "lqr", "name": "LQR (Riccati + Feedforward)", "category": "State-Space"},
            {"id": "stanley", "name": "Stanley Front-Axle", "category": "Geometric"},
            {"id": "pure_pursuit", "name": "Adaptive Pure Pursuit", "category": "Geometric"},
            {"id": "pid", "name": "PID + Curvature FF", "category": "Classical"},
        ],
    }


@router.post("/controller")
def select_controller(payload: ControllerSelectPayload) -> dict[str, Any]:
    """Switches the live tracking controller in the 20 Hz simulation loop."""
    simulation_service.select_controller(payload.controller)
    return {
        "status": "success",
        "active_controller": simulation_service.active_controller_name,
    }


@router.post("/simulation")
def control_simulation(payload: SimulationControlPayload) -> dict[str, Any]:
    """Pauses or resumes the live 20 Hz simulation loop."""
    action = payload.action.lower()
    if action == "pause":
        simulation_service.pause()
    elif action == "resume":
        simulation_service.resume()
    return {
        "status": "success",
        "is_paused": simulation_service.is_paused,
    }
