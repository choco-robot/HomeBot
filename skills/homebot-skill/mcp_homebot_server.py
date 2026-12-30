"""
HomeBot MCP Server
Model Context Protocol 服务器，封装 HomeBot 机器人控制技能
支持底盘控制、机械臂控制、视觉查询功能
使用 FastMCP 简化开发
"""

import asyncio
import json
import os
import sys
from typing import Any, Optional
from mcp.server.fastmcp import FastMCP
from pydantic import Field

# 导入 HomeBot 模块
sys.path.append(os.path.dirname(os.path.abspath(__file__)) + "/scripts")

from scripts.chassis_control import HomeBotChassisController
from scripts.arm_control import HomeBotArmController
from scripts.what_does_robot_see_workflow import WhatDoesRobotSeeWorkflow
from scripts.robot_config import ROBOT_IP, CHASSIS_PORT, ARM_PORT

# 创建 FastMCP 服务器
mcp = FastMCP("homebot")

# 初始化控制器（自动连接）
chassis_controller = HomeBotChassisController(f"tcp://{ROBOT_IP}:{CHASSIS_PORT}")
arm_controller = HomeBotArmController(f"tcp://{ROBOT_IP}:{ARM_PORT}")


def _is_success(result: Any) -> bool:
    """判断控制器返回值是否表示执行成功"""
    if isinstance(result, dict):
        return bool(result.get("success", False))
    if hasattr(result, "success"):
        return bool(result.success)
    return bool(result)


def _format_motion_result(action: str, result: Any) -> str:
    """根据控制器返回值构造诚实的执行结果文案"""
    if _is_success(result):
        return f"✅ {action}完成\n执行结果: {result}"
    detail = getattr(result, "message", result) if result is not None else False
    return f"❌ {action}失败\n执行结果: {detail}"


def _read_joint_angle(joint_name: str, fallback_states: Optional[dict] = None) -> Optional[float]:
    """读取指定关节的实测角度；无法读取时返回 None"""
    status = arm_controller.get_status()
    states = getattr(status, "joint_states", None) if status else None
    if isinstance(states, dict) and joint_name in states:
        return states[joint_name]
    if isinstance(fallback_states, dict) and joint_name in fallback_states:
        return fallback_states[joint_name]
    return None


@mcp.tool()
async def chassis_forward(cm: float = Field(description="前进的距离，单位厘米，例如 10 表示前进10厘米")) -> str:
    """让机器人底盘前进指定距离"""
    result = chassis_controller.forward_cm(cm)
    return _format_motion_result(f"机器人前进 {cm} 厘米", result)


@mcp.tool()
async def chassis_backward(cm: float = Field(description="后退的距离，单位厘米，例如 10 表示后退10厘米")) -> str:
    """让机器人底盘后退指定距离"""
    result = chassis_controller.backward_cm(cm)
    return _format_motion_result(f"机器人后退 {cm} 厘米", result)


@mcp.tool()
async def chassis_left(degrees: float = Field(description="左转的角度，单位度数，例如 90 表示左转90度")) -> str:
    """让机器人底盘左转指定角度"""
    result = chassis_controller.left_deg(degrees)
    return _format_motion_result(f"机器人左转 {degrees} 度", result)


@mcp.tool()
async def chassis_right(degrees: float = Field(description="右转的角度，单位度数，例如 90 表示右转90度")) -> str:
    """让机器人底盘右转指定角度"""
    result = chassis_controller.right_deg(degrees)
    return _format_motion_result(f"机器人右转 {degrees} 度", result)


@mcp.tool()
async def chassis_stop() -> str:
    """紧急停止机器人底盘所有运动"""
    result = chassis_controller.stop()
    return _format_motion_result("机器人紧急停止", result)


@mcp.tool()
async def arm_move_joint(
    joint_name: str = Field(description="关节名称，可选值: base(基座), shoulder(肩关节), elbow(肘关节), wrist_flex(手腕俯仰), wrist_roll(手腕翻滚), gripper(夹爪)"),
    angle: float = Field(description="目标角度，单位度数")
) -> str:
    """移动机械臂指定关节到目标角度"""
    result = arm_controller.set_joint_angle(joint_name, angle)
    if not _is_success(result):
        detail = result.message if result else False
        return f"❌ 机械臂 {joint_name} 移动到 {angle} 度失败\n执行结果: {detail}"

    achieved = _read_joint_angle(joint_name, getattr(result, "joint_states", None))
    error = round(achieved - angle, 3) if achieved is not None else None
    readback = {
        "commanded": angle,
        "achieved": achieved,
        "error": error,
    }
    return (
        f"✅ 机械臂 {joint_name} 移动指令已执行\n"
        f"执行结果: {result.success}\n"
        f"位置回读: {json.dumps(readback, ensure_ascii=False)}"
    )


@mcp.tool()
async def arm_get_positions() -> str:
    """获取机械臂所有关节当前角度位置"""
    result = arm_controller.get_status()
    if result and result.joint_states:
        return f"✅ 获取机械臂当前位置完成\n当前各关节角度: {json.dumps(result.joint_states, indent=2, ensure_ascii=False)}"
    elif result:
        return f"✅ 获取成功，但未返回关节角度\n响应: {result.message}"
    else:
        return "❌ 获取机械臂位置失败"


@mcp.tool()
async def arm_stop() -> str:
    """停止机械臂所有运动"""
    result = arm_controller.send_command({}, source="emergency", priority=4)
    if _is_success(result):
        return f"✅ 机械臂停止完成\n执行结果: {result.success}"
    detail = result.message if result else False
    return f"❌ 机械臂停止失败\n执行结果: {detail}"


@mcp.tool()
async def robot_what_does_robot_see() -> str:
    """捕获机器人摄像头最新画面，并用AI分析描述场景"""
    workflow = WhatDoesRobotSeeWorkflow()
    result = workflow.capture_and_analyze()
    if result["success"]:
        analysis_text = result["analysis"] if result["analysis"] else "图像捕获成功，但未进行分析"
        return f"✅ 视觉分析完成\n图像路径: {result['image_path']}\n场景描述: {analysis_text}"
    else:
        return f"❌ 视觉分析失败: 捕获图像未成功"


if __name__ == "__main__":
    mcp.run()
