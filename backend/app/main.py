"""
ApexPathAI Autonomous Vehicle Validation Platform — Backend Application.
"""

import logging
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles

from .api.v1.router import api_router
from .core.config import settings
from .core.database import init_db
from .core.redis import broker
from .services.simulation_service import simulation_service

# Configure structured logging
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
)
logger = logging.getLogger("apexpath.backend")


@asynccontextmanager
async def lifespan(app: FastAPI):
    """Lifecycle startup and teardown manager."""
    logger.info("Initializing ApexPathAI Autonomous Vehicle Validation Platform v%s...", settings.VERSION)
    
    # 1. Initialize Database Tables
    init_db()
    
    # 2. Connect Redis Broker
    await broker.connect()
    
    # 3. Start Autonomous 20 Hz Simulation Service
    await simulation_service.start()
    
    logger.info("ApexPathAI Backend services fully operational on port %d.", settings.PORT)
    yield
    
    # Shutdown sequence
    logger.info("Shutting down ApexPathAI simulation and broker connections...")
    await simulation_service.stop()


app = FastAPI(
    title=settings.PROJECT_NAME,
    description="""
# ApexPathAI Autonomous Vehicle Validation Platform API

Enterprise platform for autonomous driving proving ground verification, real-time telemetry streaming,
and regulatory safety compliance (ISO 26262 ASIL-D, Euro NCAP).

### 10 Core Pillars:
1. **Real-Time Monitoring:** 20 Hz low-latency WebSocket stream of vehicle pose, dynamics, and actuators.
2. **Vehicle Management:** Multi-vehicle fleet registry (F1TENTH, IndyCar AV-21, Robotaxi).
3. **Circuit Management:** 23 Grand Prix proving ground tracks with centimeter-grade racelines.
4. **Test Session Management:** State machine campaign lifecycle and sector lap timing.
5. **Localization Analytics:** Error-State Kalman Filter (15-DOF ESKF) vs. CTRV EKF comparative metrics.
6. **Vehicle Analytics:** Frenet frame cross-track errors, friction circle GG-diagrams, and MPC commands.
7. **Sensor Diagnostics:** Real-time health supervisor, Chi-squared NIS gating, and disturbance injection.
8. **Replay System:** Time-indexed frame recorder with seek scrubber and incident bookmarking.
9. **KPI Analysis:** Automated pass/fail verification against 7 core proving ground safety rules.
10. **Reporting:** Exportable regulatory dossiers in Markdown, HTML, and JSON.
""",
    version=settings.VERSION,
    lifespan=lifespan,
    docs_url="/docs",
    redoc_url="/redoc",
)

# CORS Middleware
app.add_middleware(
    CORSMiddleware,
    allow_origins=settings.CORS_ORIGINS,
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

# Mount API v1 Routes
app.include_router(api_router, prefix=settings.API_V1_PREFIX)


@app.get("/health", tags=["System Health"])
def health_check():
    """Service health and autonomous stack status check."""
    return {
        "status": "healthy",
        "service": settings.PROJECT_NAME,
        "version": settings.VERSION,
        "active_circuit": simulation_service.active_track_name,
        "active_vehicle": simulation_service.active_vehicle_id,
        "simulation_running": simulation_service.is_running and not simulation_service.is_paused,
        "estop_active": simulation_service.estop_active,
    }


# Static Frontend Mounting (serves compiled React dist if present, else zero-dependency Mission Control UI)
frontend_dist = Path(__file__).resolve().parent.parent.parent / "frontend" / "dist"
embedded_cockpit = Path(__file__).resolve().parent / "static" / "cockpit.html"
if frontend_dist.is_dir():
    app.mount("/", StaticFiles(directory=str(frontend_dist), html=True), name="frontend")
else:
    @app.get("/", include_in_schema=False)
    def root_cockpit():
        if embedded_cockpit.is_file():
            return HTMLResponse(embedded_cockpit.read_text(encoding="utf-8"))
        return HTMLResponse(f"<h1>ApexPathAI v{settings.VERSION}</h1><p><a href='/docs'>API Docs</a></p>")


def start():
    """CLI entry point for running the ApexPathAI validation server."""
    import uvicorn
    uvicorn.run("backend.app.main:app", host=settings.HOST, port=settings.PORT, reload=settings.DEBUG)


if __name__ == "__main__":
    start()
