"""Pedestrian-aware behaviour and local trajectory planning (simulation only).

The behaviour layer can only RESTRICT motion: it publishes a speed restriction enforced by the
safety supervisor, a Nav2 speed limit and a keep-out mask for Nav2's global planner. It never
publishes velocity, steering or actuator commands; Nav2 (Regulated Pure Pursuit) remains the only
controller and adas_safety_supervisor remains the final authority.
"""
