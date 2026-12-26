"""Backend-neutral rendering contract. Import adapters only in their own process."""
from .interface import Renderer

__all__ = ["Renderer"]
