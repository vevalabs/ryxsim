"""Errors the CLI reports as a message rather than a traceback."""


class SceneError(Exception):
    """A terrain or scene given by hash or path does not exist, or an external tool failed."""
