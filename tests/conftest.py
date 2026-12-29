"""Shared pytest guards ensuring unit tests never make outbound network calls."""

from __future__ import annotations

import urllib.request

import pytest


@pytest.fixture(autouse=True)
def block_outbound_http(monkeypatch: pytest.MonkeyPatch) -> None:
    """Prevent accidental live HTTP traffic during automated tests."""

    def _blocked(*_args: object, **_kwargs: object) -> None:
        raise RuntimeError("Outbound HTTP calls are blocked in automated tests; mock transport")

    monkeypatch.setattr(urllib.request, "urlopen", _blocked)
