"""The Conversation app tool, loaded by the app's own external-tool loader.

Needs the app's source: ``upstream/reachy_mini_conversation_app`` (a clone of
pollen-robotics/reachy_mini_conversation_app), or ``CONVERSATION_APP_SRC``.
"""

from __future__ import annotations

import asyncio
import importlib
import os
import sys
import types
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
TOOL_DIR = ROOT / "layers" / "turn_towards_person" / "conversation_app"
APP_SRC = Path(
    os.environ.get(
        "CONVERSATION_APP_SRC",
        ROOT.parents[1] / "upstream" / "reachy_mini_conversation_app" / "src",
    )
)
os.environ.setdefault("REACHY_MINI_SKIP_DOTENV", "1")


@unittest.skipUnless((APP_SRC / "reachy_mini_conversation_app").is_dir(), "conversation app source not present")
class ToolTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        sys.path.insert(0, str(APP_SRC))
        import httpx

        cls.httpx = httpx
        cls.config_mod = importlib.import_module("reachy_mini_conversation_app.config")

    def setUp(self) -> None:
        sys.path.insert(0, str(TOOL_DIR))
        self.addCleanup(sys.path.remove, str(TOOL_DIR))
        sys.modules.pop("turn_towards_person", None)
        self.tool_module = importlib.import_module("turn_towards_person")
        self.requests: list[str] = []
        self.status = 200
        self.manager = mock.Mock()
        client = types.SimpleNamespace(host="127.0.0.1", port=8000)
        self.deps = types.SimpleNamespace(
            reachy_mini=types.SimpleNamespace(client=client), movement_manager=self.manager
        )

        self.detail = ""
        self.live_mode = None  # head_mode answered by /status; None = no answer

        def handler(request: object) -> object:
            self.requests.append(str(request.url))
            if str(request.url).endswith("/status"):
                if self.live_mode is None:
                    raise self.httpx.ConnectError("refused", request=request)
                return self.httpx.Response(200, json={"head_mode": self.live_mode})
            if self.status is None:
                raise self.httpx.ConnectError("refused", request=request)
            return self.httpx.Response(self.status, json={"detail": self.detail})

        real = self.httpx.AsyncClient
        patcher = mock.patch.object(
            self.tool_module.httpx, "AsyncClient",
            lambda **kw: real(transport=self.httpx.MockTransport(handler), **kw),
        )
        patcher.start()
        self.addCleanup(patcher.stop)

    def call(self, **kwargs: object) -> dict:
        return asyncio.run(self.tool_module.TurnTowardsPerson()(self.deps, **kwargs))

    def test_turn_towards_starts_tracking_and_selects_the_head_mode(self) -> None:
        self.assertEqual(self.call(mode="turn_towards"), {"status": "turning towards you"})
        self.manager.set_head_tracking.assert_called_once_with(True)
        self.assertEqual(self.requests, ["http://127.0.0.1:8000/api/layers/turn-towards-person/enable"])

    def test_track_face_selects_pollens_head_behaviour(self) -> None:
        self.assertEqual(self.call(mode="track_face"), {"status": "following your face"})
        self.manager.set_head_tracking.assert_called_once_with(True)
        self.assertTrue(self.requests[0].endswith("/disable"))

    def test_stop_goes_through_the_app_only(self) -> None:
        self.assertEqual(self.call(mode="stop"), {"status": "stopped following"})
        self.manager.set_head_tracking.assert_called_once_with(False)
        self.assertEqual(self.requests, [])

    def test_without_the_layer_it_falls_back_to_face_tracking(self) -> None:
        self.status = 404
        self.assertIn("following their face instead", self.call(mode="turn_towards")["error"])
        self.manager.set_head_tracking.assert_called_once_with(True)
        self.manager.reset_mock()
        self.status, self.detail = 503, "turn-towards-person is not running"
        self.assertEqual(self.call(mode="track_face"), {"status": "following your face"})
        self.manager.set_head_tracking.assert_called_once_with(True)

    def test_a_robot_that_is_not_awake_starts_nothing(self) -> None:
        self.status, self.detail = 409, "motors are disabled, not enabled: wake the robot first"
        result = self.call(mode="turn_towards")
        self.assertIn("wake the robot first", result["error"])
        self.manager.set_head_tracking.assert_not_called()

    def test_an_unconfirmed_outcome_is_a_failure_not_a_fallback(self) -> None:
        for status in (None, 500):
            self.status = status
            for mode in ("turn_towards", "track_face"):
                result = self.call(mode=mode)
                self.assertIn("did not confirm", result["error"], (status, mode))
        self.manager.set_head_tracking.assert_not_called()

    def test_an_ambiguous_outcome_confirmed_by_the_live_mode_goes_on(self) -> None:
        self.status = None
        self.live_mode = "turn towards the person"
        self.assertEqual(self.call(mode="turn_towards"), {"status": "turning towards you"})
        self.manager.set_head_tracking.assert_called_once_with(True)
        self.assertTrue(self.requests[-1].endswith("/status"))
        self.manager.reset_mock()
        self.assertIn("error", self.call(mode="track_face"))  # live mode is still "turn"
        self.manager.set_head_tracking.assert_not_called()

    def test_the_tool_uses_the_layers_mode_names(self) -> None:
        layer_source = (TOOL_DIR.parent / "turn_towards_person.py").read_text()
        for name in (self.tool_module.TURN_MODE, self.tool_module.TRACK_MODE):
            self.assertIn(f'"{name}"', layer_source)

    def test_the_tool_calls_the_layers_own_routes(self) -> None:
        layer_source = (TOOL_DIR.parent / "turn_towards_person.py").read_text()
        self.assertIn(f'ROUTE_PREFIX = "{self.tool_module.ROUTE_PREFIX}"', layer_source)
        for path in ("/enable", "/disable"):
            self.assertIn(f'("{path}", ', layer_source)

    def test_bad_mode(self) -> None:
        self.assertIn("error", self.call(mode="sideways"))
        self.manager.set_head_tracking.assert_not_called()

    def test_the_app_loads_it_as_an_external_tool(self) -> None:
        cfg = self.config_mod.config
        with mock.patch.multiple(
            cfg, TOOLS_DIRECTORY=TOOL_DIR, AUTOLOAD_EXTERNAL_TOOLS=True,
            REACHY_MINI_CUSTOM_PROFILE=None,
        ):
            for name in list(sys.modules):
                if name.startswith(("reachy_mini_conversation_app.tools.",
                                    "reachy_mini_conversation_app._external_tools.")):
                    sys.modules.pop(name, None)
            core = importlib.import_module("reachy_mini_conversation_app.tools.core_tools")
            core.initialize_tools(force=True)
            self.assertIn("turn_towards_person", core.ALL_TOOLS)
            spec = core.ALL_TOOLS["turn_towards_person"].spec()
            self.assertEqual(spec["parameters"]["required"], ["mode"])
            names = set(self.config_mod.list_tool_module_names(TOOL_DIR))
            builtin = set(self.config_mod.list_tool_module_names(
                APP_SRC / "reachy_mini_conversation_app" / "tools"))
            self.assertEqual(names & builtin, set())  # no name collision


if __name__ == "__main__":
    unittest.main()
