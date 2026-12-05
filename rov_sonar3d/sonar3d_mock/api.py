"""FastAPI app: the Sonar 3D-15's HTTP integration API (/api/v1/integration), plus mock controls.

The integration endpoints mirror the real unit's swagger.json (paths, JSON bodies, 204 on
success, 400 on bad input), so wlsonar's Sonar3D client and our driver can't tell the
difference. Mock-only endpoints live under /mock.
"""

from contextlib import asynccontextmanager
from datetime import datetime, timezone
from typing import Literal

from fastapi import APIRouter, Body, FastAPI, HTTPException, Request, Response
from fastapi.exceptions import RequestValidationError
from fastapi.responses import JSONResponse
from pydantic import BaseModel, Field

from .device import MockSonar3D
from .simulator import Scene

MAX_RANGE_M = 16.0    # largest range the real unit accepts (firmware 1.8.0); 16.5 is rejected


class RangeBody(BaseModel):
    min: float = Field(..., ge=0)
    max: float = Field(..., gt=0)


class UdpConfig(BaseModel):
    mode: Literal["multicast", "unicast", "disabled"]
    unicast_destination_ip: str = ""
    unicast_destination_port: int = Field(0, ge=0, le=65535)


def create_app(serial="0x00000000", version="1.7.0"):
    @asynccontextmanager
    async def lifespan(app):
        app.state.sonar = sonar = MockSonar3D(serial=serial, version=version)
        await sonar.start()
        try:
            yield
        finally:
            await sonar.stop()

    app = FastAPI(title="Water Linked Sonar 3D-15 mock", lifespan=lifespan,
                  description="Mirror of the Sonar 3D-15 integration API, sending synthetic RIP2 range images.")

    @app.exception_handler(RequestValidationError)
    async def bad_request(_request: Request, exc: RequestValidationError):
        return JSONResponse(status_code=400, content={"error": str(exc.errors()[0].get("msg", exc))})

    def sonar() -> MockSonar3D:
        return app.state.sonar

    v1 = APIRouter(prefix="/api/v1/integration")

    @v1.get("/about")
    def about():
        return {"chipid": serial, "hardware_revision": 1, "is_ready": True, "product_id": 21045,
                "product_name": "Sonar 3D-15", "variant": "mock", "version": f"{version} (mock)",
                "version_short": version}

    @v1.get("/status")
    def status():
        ok = lambda id_, msg: {"id": id_, "message": msg, "operational": True, "status": "ok"}  # noqa: E731
        return {"api": ok("api-normal", "Integration API is operational"),
                "systems_check": ok("systems-check-ok", "All systems nominal (mock)"),
                "temperature": ok("temperature-normal", "Temperature is normal"),
                "time": ok("time-normal", "Time is set")}

    @v1.get("/temperature")
    def temperature():
        return 31.5

    @v1.get("/acoustics/enabled")
    def get_acoustics_enabled():
        return sonar().acoustics_enabled

    @v1.post("/acoustics/enabled", status_code=204)
    def set_acoustics_enabled(enabled: bool = Body(...)):
        sonar().acoustics_enabled = enabled
        return Response(status_code=204)

    @v1.get("/acoustics/mode")
    def get_mode():
        return sonar().mode

    @v1.post("/acoustics/mode", status_code=204)
    def set_mode(mode: Literal["low-frequency", "high-frequency"] = Body(...)):
        sonar().mode = mode
        return Response(status_code=204)

    @v1.get("/acoustics/range")
    def get_range():
        lo, hi = sonar().range
        return {"min": lo, "max": hi}

    @v1.post("/acoustics/range", status_code=204)
    def set_range(body: RangeBody):
        if body.min >= body.max or body.max > MAX_RANGE_M:
            raise HTTPException(400, f"range must satisfy 0 <= min < max <= {MAX_RANGE_M:g}")
        sonar().range = (body.min, body.max)
        return Response(status_code=204)

    @v1.get("/acoustics/salinity")
    def get_salinity():
        return sonar().salinity

    @v1.post("/acoustics/salinity", status_code=204)
    def set_salinity(salinity: Literal["fresh", "salt"] = Body(...)):
        sonar().salinity = salinity
        return Response(status_code=204)

    @v1.get("/acoustics/speed_of_sound")
    def get_speed_of_sound():
        return sonar().speed_of_sound

    @v1.post("/acoustics/speed_of_sound", status_code=204)
    def set_speed_of_sound(speed: float = Body(..., ge=0)):
        sonar().speed_of_sound = speed
        return Response(status_code=204)

    @v1.get("/output/imu-batch/enabled")
    def get_imu_batch():
        return sonar().imu_batch_enabled

    @v1.post("/output/imu-batch/enabled", status_code=204)
    def set_imu_batch(enabled: bool = Body(...)):
        sonar().imu_batch_enabled = enabled
        return Response(status_code=204)

    @v1.get("/udp")
    def get_udp():
        return sonar().udp

    @v1.post("/udp", status_code=204)
    def set_udp(cfg: UdpConfig):
        if cfg.mode == "unicast" and (not cfg.unicast_destination_ip or not cfg.unicast_destination_port):
            raise HTTPException(400, "unicast needs unicast_destination_ip and unicast_destination_port")
        sonar().udp = cfg.model_dump()
        return Response(status_code=204)

    @v1.get("/time/status")
    def time_status():
        return {"ntp_seconds_since_last_sync": None, "ntp_synced": False, "ntp_synced_to": "",
                "system_time": datetime.now(timezone.utc).isoformat()}

    app.include_router(v1)

    # -- mock-only controls ----------------------------------------------------

    @app.get("/mock/status")
    def mock_status():
        s = sonar()
        dest = s.destination()
        return {"acoustics_enabled": s.acoustics_enabled, "mode": s.mode, "range": s.range,
                "udp": s.udp, "sending_to": f"{dest[0]}:{dest[1]}" if dest and s.acoustics_enabled else None,
                "shots_sent": s.shots_sent, "sequence_id": s.sequence_id}

    @app.get("/mock/scene", response_model=Scene)
    def get_scene():
        return sonar().sim.scene

    @app.put("/mock/scene", response_model=Scene)
    def set_scene(scene: Scene):
        """Replace the simulated surroundings (seabed depth, wall, poles, rocks, noise...)."""
        sonar().sim.set_scene(scene)
        return scene

    return app
