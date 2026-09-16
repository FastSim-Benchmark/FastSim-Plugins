"""Session-local ownership of cuRobo's shared robot workspaces."""

from __future__ import annotations

from .backend import CuroboBackend, CuroboWorkspace
from .config import CuroboConfig


class CuroboSessionFactory:
    def __init__(self) -> None:
        self._workspaces: dict[str, CuroboWorkspace] = {}

    def __call__(self, config: CuroboConfig, robot_key: str | None) -> CuroboBackend:
        backend = CuroboBackend(config)
        if robot_key is None:
            return backend
        workspace = self._workspaces.get(robot_key)
        if workspace is None:
            workspace = CuroboWorkspace()
            self._workspaces[robot_key] = workspace
        try:
            backend.bind_workspace(workspace)
        except BaseException as failure:
            try:
                backend.close()
            except BaseException as cleanup_error:
                failure.add_note(f"cuRobo factory cleanup also failed: {type(cleanup_error).__name__}: {cleanup_error}")
            raise
        return backend
