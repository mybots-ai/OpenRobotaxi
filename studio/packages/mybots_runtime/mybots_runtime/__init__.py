"""MyBots Studio runtime core.

Pure modules (no Isaac imports; ``pxr`` only lazily): ``frames``, ``vehicle``, ``rig``, ``profiles``, ``pins``,
``coverage``. Isaac-side modules (``sim``) arrive in M3/M4 and never import ``pxr`` before ``SimulationApp`` starts.
"""
__version__ = "0.2.0"          # recorded as manifest.runtime_version (since v0.1.1)
