import asyncio
import logging
from functools import wraps
from typing import Callable, TypeVar

from fastapi import HTTPException

logger = logging.getLogger(__name__)

from leibniz.core.errors import (
    EphemerisError,
    EphemerisUnavailableError,
    NativeError,
    ValidationError,
)

T = TypeVar("T")


def handle_error(fn: Callable[..., T]) -> Callable[..., T]:
    """Handle errors and return HTTP responses."""
    @wraps(fn)
    def sync_wrapper(*args, **kwargs) -> T:
        try:
            return fn(*args, **kwargs)
        except ImportError as e:
            raise HTTPException(status_code=500, detail=str(e)) from e
        except ValidationError as e:
            logger.warning("validation error in %s: %s", fn.__qualname__, e)
            raise HTTPException(status_code=400, detail=str(e)) from e
        except EphemerisUnavailableError as e:
            raise HTTPException(status_code=404, detail=str(e)) from e
        except EphemerisError as e:
            logger.exception("ephemeris error in %s", fn.__qualname__)
            raise HTTPException(status_code=500, detail=str(e)) from e
        except NativeError as e:
            logger.exception("native error in %s", fn.__qualname__)
            raise HTTPException(status_code=500, detail=str(e)) from e
        except HTTPException:
            raise
        except Exception as e:
            logger.exception("unhandled error in %s", fn.__qualname__)
            raise HTTPException(status_code=500, detail=str(e)) from e

    @wraps(fn)
    async def async_wrapper(*args, **kwargs) -> T:
        try:
            return await fn(*args, **kwargs)
        except ImportError as e:
            raise HTTPException(status_code=500, detail=str(e)) from e
        except ValidationError as e:
            logger.warning("validation error in %s: %s", fn.__qualname__, e)
            raise HTTPException(status_code=400, detail=str(e)) from e
        except EphemerisUnavailableError as e:
            raise HTTPException(status_code=404, detail=str(e)) from e
        except EphemerisError as e:
            logger.exception("ephemeris error in %s", fn.__qualname__)
            raise HTTPException(status_code=500, detail=str(e)) from e
        except NativeError as e:
            logger.exception("native error in %s", fn.__qualname__)
            raise HTTPException(status_code=500, detail=str(e)) from e
        except HTTPException:
            raise
        except Exception as e:
            logger.exception("unhandled error in %s", fn.__qualname__)
            raise HTTPException(status_code=500, detail=str(e)) from e

    if asyncio.iscoroutinefunction(fn):
        return async_wrapper
    return sync_wrapper