"""Run the backend:  python -m adas_dashboard   (after 'source scripts/env.sh')."""
from __future__ import annotations

import uvicorn

from .config.settings import load_settings
from .logging_setup import configure_logging
from .main import create_app


def main() -> None:
    settings = load_settings()
    configure_logging(settings.log_level)
    app = create_app(settings)
    uvicorn.run(app, host=settings.host, port=settings.port, log_config=None, ws_max_size=65536,
                ws_ping_interval=20.0, ws_ping_timeout=20.0, timeout_graceful_shutdown=10)


if __name__ == "__main__":
    main()
