"""rclpy transport for the C++ executor boundary (R3e3a).

This is the production-side `ExecutorPort`: it publishes the internal
`jcheng_rt_executor_msgs` plan/hold messages on domain 41 and feeds reports back
to a `StreamingSession`. It owns no state beyond the publishers/subscriber and
never writes a terminal result.
"""

from __future__ import annotations

import array
from typing import TYPE_CHECKING

from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from jcheng_rt_executor_msgs.msg import ExecutionPlan as PlanMsg
from jcheng_rt_executor_msgs.msg import ExecutionReport as ReportMsg
from jcheng_rt_executor_msgs.msg import HoldCommand as HoldMsg
from jcheng_rt_executor_msgs.msg import Segment as SegmentMsg
from jcheng_system_core.streaming_session import ExecutionReport

if TYPE_CHECKING:
    from jcheng_system_core.streaming_session import ExecutionPlan, StreamingSession

STATE_NAMES = {0: "IDLE", 1: "EXECUTING", 2: "HOLD", 3: "FAULT"}
REASON_CODES = {
    "OPERATOR": 1,
    "TASK": 2,
    "LEASE": 3,
    "SAFETY": 4,
    "FAULT": 5,
}

DEFAULT_PLAN_TOPIC = "/jcheng_rt_executor/plan"
DEFAULT_HOLD_TOPIC = "/jcheng_rt_executor/hold"
DEFAULT_REPORT_TOPIC = "/jcheng_rt_executor/report"


def _qos(depth: int = 10) -> QoSProfile:
    return QoSProfile(
        depth=depth,
        history=HistoryPolicy.KEEP_LAST,
        reliability=ReliabilityPolicy.RELIABLE,
    )


def _arr(values, width: int) -> array.array:
    if values:
        return array.array("d", values)
    return array.array("d", [0.0] * width)


class RosExecutorPort:
    """`ExecutorPort` backed by rclpy; bind it to a `StreamingSession`."""

    def __init__(
        self,
        node: Node,
        *,
        plan_topic: str = DEFAULT_PLAN_TOPIC,
        hold_topic: str = DEFAULT_HOLD_TOPIC,
        report_topic: str = DEFAULT_REPORT_TOPIC,
        depth: int = 10,
    ) -> None:
        self._node = node
        self.session: StreamingSession | None = None
        self._plan_pub = node.create_publisher(PlanMsg, plan_topic, _qos(depth))
        self._hold_pub = node.create_publisher(HoldMsg, hold_topic, _qos(depth))
        self._report_sub = node.create_subscription(
            ReportMsg, report_topic, self._on_report, _qos(depth)
        )

    def bind_session(self, session: StreamingSession) -> None:
        self.session = session

    def send_plan(self, plan: ExecutionPlan) -> bool:
        msg = PlanMsg()
        msg.plan_id = plan.plan_id
        msg.executor_epoch = plan.epoch
        msg.chain_id = plan.chain_id
        msg.start_time_ns = plan.start_time_ns
        msg.commit_horizon_ns = plan.commit_horizon_ns
        for segment in plan.segments:
            out = SegmentMsg()
            out.t0_ns = segment.t0_ns
            out.t1_ns = segment.t1_ns
            width = len(segment.q0)
            out.q0 = _arr(segment.q0, width)
            out.q1 = _arr(segment.q1, width)
            out.v0 = _arr(segment.v0, width)
            out.v1 = _arr(segment.v1, width)
            out.a0 = _arr(segment.a0, width)
            out.a1 = _arr(segment.a1, width)
            msg.segments.append(out)
        self._plan_pub.publish(msg)
        return True

    def send_hold(self, epoch: int, reason: str) -> bool:
        msg = HoldMsg()
        msg.executor_epoch = epoch
        msg.reason = REASON_CODES.get(reason, REASON_CODES["OPERATOR"])
        self._hold_pub.publish(msg)
        return True

    def _on_report(self, msg: ReportMsg) -> None:
        if self.session is None:
            return
        self.session.on_report(
            ExecutionReport(
                plan_id=msg.plan_id,
                epoch=msg.executor_epoch,
                state=STATE_NAMES.get(msg.state, "UNKNOWN"),
                applied_segment=msg.applied_segment,
                underrun=bool(msg.underrun),
                completed=bool(msg.completed),
                hold_applied_epoch=msg.hold_applied_epoch,
                fault_code=msg.fault_code,
                measured_q=tuple(float(x) for x in msg.measured_q),
                measured_quality=msg.measured_quality,
                measured_stamp_ns=int(msg.measured_stamp_ns),
                measured_v=tuple(float(x) for x in msg.measured_v),
                measured_valid_mask=int(msg.measured_valid_mask),
                now_ns=int(msg.now_ns),
            )
        )
