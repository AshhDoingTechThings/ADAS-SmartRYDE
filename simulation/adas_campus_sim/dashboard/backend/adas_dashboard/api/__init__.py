"""HTTP and WebSocket routers."""
from . import live, map, navigation, safety, scenarios, system, vehicle

ROUTERS = [system.router, vehicle.router, navigation.router, safety.router, scenarios.router, map.router, live.router]

__all__ = ["ROUTERS"]
