"""Indexed reads for admitted immutable merge inputs, using the shared format reader.

Finalized scope checks the bounded index/footer, then validates each selected
record. It is not a whole-file independent integrity scan. Compression is handled
transparently by the format reader, including legacy raw records.
"""
from fastsim_recording_format import FSRReader


class MergeIndexReader(FSRReader):
    def __init__(self, port, *, limits=None):
        super().__init__(port, limits=limits, validation="finalized")
