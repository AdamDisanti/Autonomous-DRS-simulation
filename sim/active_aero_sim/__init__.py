"""Software-in-the-loop simulator for the active aero supervisor.

SIMULATION ONLY. Synthetic thresholds and actuator physics; not vehicle-ready.
All supervisor decisions come from the portable C core via ctypes.
"""
__all__ = ["Sim"]


def __getattr__(name):
    # Lazy, so modules that don't need the C core (lap sim, MATLAB tools) import without it being built.
    if name == "Sim":
        from .sim import Sim
        return Sim
    raise AttributeError(name)
