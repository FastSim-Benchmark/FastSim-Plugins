"""MCP stdio gateway for the bounded public FastSim HTTP API."""

from .client import FastSimHttpClient, HttpClientSettings
from .server import create_mcp_server

__version__ = "0.1.4"

__all__ = (
    "FastSimHttpClient",
    "HttpClientSettings",
    "__version__",
    "create_mcp_server",
)
