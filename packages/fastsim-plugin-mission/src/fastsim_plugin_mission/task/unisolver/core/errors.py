class SolverError(RuntimeError):
    """Base exception for solver infrastructure failures."""


class ConfigurationError(SolverError, ValueError):
    """Raised when a backend or robot configuration is invalid."""


class BackendNotAvailableError(SolverError, ImportError):
    """Raised when an optional solver dependency is not installed."""


class UnsupportedCapabilityError(SolverError):
    """Raised when a backend does not implement a requested capability."""


class FrameMismatchError(SolverError, ValueError):
    """Raised when request values use different coordinate frames."""


class StaleRevisionError(SolverError):
    """Raised when world, robot-root, or robot-state revision regresses."""


class SessionClosedError(SolverError):
    """Raised when a closed realtime session is used."""


class InvalidBackendRegistrationError(SolverError, ValueError):
    """A backend id or factory is invalid."""


class DuplicateBackendError(SolverError):
    """A backend id is already registered."""


class UnknownBackendError(SolverError, LookupError):
    """A requested backend id is not registered."""


class BackendDiscoveryError(SolverError):
    """Backend entry-point discovery failed."""


class BackendCreationError(SolverError):
    """A registered backend factory could not construct a backend."""


RegistryError = (
    InvalidBackendRegistrationError
    | DuplicateBackendError
    | UnknownBackendError
    | BackendDiscoveryError
    | BackendCreationError
)
