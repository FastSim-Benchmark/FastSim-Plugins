"""Deterministic, independently served FastSim model reference."""

from ._contract import ADAPTER_ID, ADAPTER_VERSION, REFERENCE_CODEC, TRANSPORT_ID, TRANSPORT_VERSION
from .adapter import ReferenceJointAdapter, ReferenceJointAdapterFactory, adapter_factory
from .transport import ReferenceTcpTransport, ReferenceTcpTransportFactory, transport_factory

__all__ = (
    "ADAPTER_ID",
    "ADAPTER_VERSION",
    "REFERENCE_CODEC",
    "TRANSPORT_ID",
    "TRANSPORT_VERSION",
    "ReferenceJointAdapter",
    "ReferenceJointAdapterFactory",
    "ReferenceTcpTransport",
    "ReferenceTcpTransportFactory",
    "adapter_factory",
    "transport_factory",
)
