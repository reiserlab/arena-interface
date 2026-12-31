"""Settings for every test of the repository."""

from __future__ import annotations

import pytest

from arena_interface import device


@pytest.fixture(autouse=True)
def _no_wait_before_the_first_request(
    request: pytest.FixtureRequest, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Connect without the wait that lets a controller drop a cut-off command.

    The tests connect to a simulated controller hundreds of times. A test
    marked ``connect_wait`` or ``hardware`` keeps the wait of the library.
    """
    node = request.node
    if not (
        node.get_closest_marker("hardware") or node.get_closest_marker("connect_wait")
    ):
        monkeypatch.setattr(device, "CONNECT_QUIET", 0.0)
