import asyncio
import logging
from functools import wraps
from typing import Callable, TypeVar

from fastapi import HTTPException

from leibniz.core.errors import (
    EphemerisError,
    EphemerisUnavailableError,
    NativeError,
    ValidationError,
)

logger = logging.getLogger(__name__)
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
            logger.warning("%s: ValidationError -> 400: %s", fn.__name__, e)
            raise HTTPException(status_code=400, detail=str(e)) from e
        except EphemerisUnavailableError as e:
            logger.warning("%s: EphemerisUnavailableError -> 404: %s", fn.__name__, e)
            raise HTTPException(status_code=404, detail=str(e)) from e
        except EphemerisError as e:
            logger.exception("%s: EphemerisError -> 500: %s", fn.__name__, e)
            raise HTTPException(status_code=500, detail=str(e)) from e
        except NativeError as e:
            logger.exception("%s: NativeError -> 500: %s", fn.__name__, e)
            raise HTTPException(status_code=500, detail=str(e)) from e
        except Exception as e:
            logger.exception("Unhandled exception in %s", fn.__name__)
            raise HTTPException(status_code=500, detail=str(e)) from e


    @wraps(fn)
    async def async_wrapper(*args, **kwargs) -> T:
        try:
            return await fn(*args, **kwargs)
        except ImportError as e:
            raise HTTPException(status_code=500, detail=str(e)) from e
        except ValidationError as e:
            logger.warning("%s: ValidationError -> 400: %s", fn.__name__, e)
            raise HTTPException(status_code=400, detail=str(e)) from e
        except EphemerisUnavailableError as e:
            logger.warning("%s: EphemerisUnavailableError -> 404: %s", fn.__name__, e)
            raise HTTPException(status_code=404, detail=str(e)) from e
        except EphemerisError as e:
            logger.exception("%s: EphemerisError -> 500: %s", fn.__name__, e)
            raise HTTPException(status_code=500, detail=str(e)) from e
        except NativeError as e:
            logger.exception("%s: NativeError -> 500: %s", fn.__name__, e)
            raise HTTPException(status_code=500, detail=str(e)) from e
        except Exception as e:
            logger.exception("Unhandled exception in %s", fn.__name__)
            raise HTTPException(status_code=500, detail=str(e)) from e

    if asyncio.iscoroutinefunction(fn):
        return async_wrapper
    return sync_wrapper