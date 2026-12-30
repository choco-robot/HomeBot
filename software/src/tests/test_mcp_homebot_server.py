import importlib.util
import json
import os
import sys
import types
import unittest
from dataclasses import dataclass
from typing import Dict, Optional
from unittest.mock import MagicMock


@dataclass
class _FakeArbiterResponse:
    success: bool
    message: str = ""
    current_owner: str = "picoclaw"
    current_priority: int = 2
    joint_states: Optional[Dict[str, float]] = None


def _load_mcp_server():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    server_path = os.path.join(repo_root, "skills", "homebot-skill", "mcp_homebot_server.py")

    stub_names = [
        "mcp",
        "mcp.server",
        "mcp.server.fastmcp",
        "pydantic",
        "scripts",
        "scripts.chassis_control",
        "scripts.arm_control",
        "scripts.what_does_robot_see_workflow",
        "scripts.robot_config",
    ]
    saved = {name: sys.modules[name] for name in stub_names if name in sys.modules}
    saved_path = list(sys.path)

    class _FakeFastMCP:
        def __init__(self, name):
            self.name = name

        def tool(self):
            def decorator(fn):
                return fn
            return decorator

        def run(self):
            pass

    mcp_mod = types.ModuleType("mcp")
    mcp_srv = types.ModuleType("mcp.server")
    mcp_fast = types.ModuleType("mcp.server.fastmcp")
    mcp_fast.FastMCP = _FakeFastMCP

    pydantic_mod = types.ModuleType("pydantic")
    pydantic_mod.Field = lambda **kwargs: None

    scripts_pkg = types.ModuleType("scripts")
    chassis_mod = types.ModuleType("scripts.chassis_control")
    chassis_mod.HomeBotChassisController = MagicMock(return_value=MagicMock())
    arm_mod = types.ModuleType("scripts.arm_control")
    arm_mod.HomeBotArmController = MagicMock(return_value=MagicMock())
    wf_mod = types.ModuleType("scripts.what_does_robot_see_workflow")
    wf_mod.WhatDoesRobotSeeWorkflow = MagicMock()
    cfg_mod = types.ModuleType("scripts.robot_config")
    cfg_mod.ROBOT_IP = "127.0.0.1"
    cfg_mod.CHASSIS_PORT = 5556
    cfg_mod.ARM_PORT = 5557

    sys.modules["mcp"] = mcp_mod
    sys.modules["mcp.server"] = mcp_srv
    sys.modules["mcp.server.fastmcp"] = mcp_fast
    sys.modules["pydantic"] = pydantic_mod
    sys.modules["scripts"] = scripts_pkg
    sys.modules["scripts.chassis_control"] = chassis_mod
    sys.modules["scripts.arm_control"] = arm_mod
    sys.modules["scripts.what_does_robot_see_workflow"] = wf_mod
    sys.modules["scripts.robot_config"] = cfg_mod

    try:
        spec = importlib.util.spec_from_file_location("mcp_homebot_server_testmod", server_path)
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        sys.path[:] = saved_path
        for name in stub_names:
            if name in saved:
                sys.modules[name] = saved[name]
            else:
                sys.modules.pop(name, None)


class McpHomebotServerMotionResultTest(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.mod = _load_mcp_server()

    async def test_chassis_forward_failure_does_not_report_success(self):
        self.mod.chassis_controller.forward_cm.return_value = False
        out = await self.mod.chassis_forward(10.0)
        self.assertIn("❌", out)
        self.assertNotIn("✅", out)
        self.assertNotIn("完成", out)

    async def test_chassis_backward_left_right_failure_do_not_report_success(self):
        self.mod.chassis_controller.backward_cm.return_value = False
        self.mod.chassis_controller.left_deg.return_value = False
        self.mod.chassis_controller.right_deg.return_value = False

        for fn, arg in (
            (self.mod.chassis_backward, 5.0),
            (self.mod.chassis_left, 90.0),
            (self.mod.chassis_right, 45.0),
        ):
            out = await fn(arg)
            self.assertIn("❌", out)
            self.assertNotIn("✅", out)
            self.assertNotIn("完成", out)

    async def test_chassis_stop_dict_failure_reports_failure(self):
        self.mod.chassis_controller.stop.return_value = {
            "success": False,
            "message": "Not connected",
        }
        out = await self.mod.chassis_stop()
        self.assertIn("❌", out)
        self.assertNotIn("✅", out)
        self.assertNotIn("完成", out)

    async def test_chassis_forward_success_reports_success(self):
        self.mod.chassis_controller.forward_cm.return_value = True
        out = await self.mod.chassis_forward(10.0)
        self.assertIn("✅", out)
        self.assertIn("完成", out)

    async def test_arm_move_joint_failure_does_not_report_success(self):
        self.mod.arm_controller.set_joint_angle.return_value = _FakeArbiterResponse(
            success=False, message="优先级不足"
        )
        out = await self.mod.arm_move_joint("shoulder", 30.0)
        self.assertIn("❌", out)
        self.assertNotIn("✅", out)
        self.assertNotIn("完成", out)

    async def test_arm_move_joint_none_does_not_report_success(self):
        self.mod.arm_controller.set_joint_angle.return_value = None
        out = await self.mod.arm_move_joint("shoulder", 30.0)
        self.assertIn("❌", out)
        self.assertNotIn("✅", out)
        self.assertNotIn("完成", out)

    async def test_arm_move_joint_success_includes_measured_readback(self):
        self.mod.arm_controller.set_joint_angle.return_value = _FakeArbiterResponse(
            success=True, message="指令已接受"
        )
        self.mod.arm_controller.get_status.return_value = _FakeArbiterResponse(
            success=True,
            message="ok",
            joint_states={"shoulder": 28.5},
        )
        out = await self.mod.arm_move_joint("shoulder", 30.0)
        self.assertIn("✅", out)
        self.assertIn("28.5", out)
        self.assertIn("-1.5", out)

    async def test_arm_move_joint_success_with_unavailable_readback_reports_null(self):
        self.mod.arm_controller.set_joint_angle.return_value = _FakeArbiterResponse(
            success=True, message="指令已接受"
        )
        self.mod.arm_controller.get_status.return_value = None
        out = await self.mod.arm_move_joint("shoulder", 30.0)
        self.assertIn("✅", out)
        self.assertIn('"achieved": null', out)

    async def test_arm_stop_failure_does_not_report_success(self):
        self.mod.arm_controller.send_command.return_value = _FakeArbiterResponse(
            success=False, message="超时"
        )
        out = await self.mod.arm_stop()
        self.assertIn("❌", out)
        self.assertNotIn("✅", out)
        self.assertNotIn("完成", out)


if __name__ == "__main__":
    unittest.main()
