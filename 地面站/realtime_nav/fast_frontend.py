"""Compatibility entry for the packaged, explicitly stateful optical frontend."""
from .algorithm.frontend import RawStream, warmup

__all__ = ['RawStream', 'warmup']
