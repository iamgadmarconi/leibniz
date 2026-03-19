"""Leibniz server - FastAPI application with route modules."""

import logging
from pathlib import Path

import numpy as np
from fastapi import FastAPI, Request
from fastapi.encoders import (
    ENCODERS_BY_TYPE,
    encoders_by_class_tuples,
    generate_encoders_by_class_tuples,
)
from fastapi.exceptions import RequestValidationError
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import JSONResponse
from fastapi.staticfiles import StaticFiles

from .routes import all_routers

logger = logging.getLogger(__name__)

_numpy_encoders = {
    np.ndarray: lambda o: o.tolist(),
    np.integer: int,
    np.floating: float,
    np.bool_: bool,
}

ENCODERS_BY_TYPE.update(_numpy_encoders)

encoders_by_class_tuples.clear()
encoders_by_class_tuples.update(
    generate_encoders_by_class_tuples(ENCODERS_BY_TYPE)
)

app = FastAPI(
    title="Leibniz Astrodynamics Toolkit",
    version="0.1.0",
    description="API-first astrodynamics simulation toolkit powered by native Rust integrators.",
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.exception_handler(RequestValidationError)
async def validation_exception_handler(request: Request, exc: RequestValidationError):
    """Log validation errors (422) with request path and body for debugging."""
    body = None
    try:
        body = await request.body()
        body_str = body.decode("utf-8", errors="replace") if body else None
    except Exception:
        body_str = "<unable to read body>"
    logger.warning(
        "Validation error on %s %s: %s | body=%s",
        request.method,
        request.url.path,
        exc.errors(),
        body_str[:500] if body_str else None,
    )
    return JSONResponse(
        status_code=422,
        content={"detail": exc.errors(), "body_preview": body_str[:200] if body_str else None},
    )


for router in all_routers:
    app.include_router(router)

# Static files (web UI)
WEB_DIR = Path(__file__).resolve().parent.parent / "web"
if WEB_DIR.is_dir():
    app.mount("/", StaticFiles(directory=str(WEB_DIR), html=True), name="web")
