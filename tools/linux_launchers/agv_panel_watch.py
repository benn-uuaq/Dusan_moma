#!/usr/bin/env python3
"""「AGV 테스트 PLC」 조작 패널 창이 닫히기를 기다린다 (2026-12-10).

AGV 담당 agv_controller 는 조작 패널(debug_ui) 창을 닫아도 차량 제어를 계속한다(steer_agv main.py — 일부러
그렇게 만들었고, 그 코드는 AGV 담당 소유라 고치지 않는다). 그래서 패널만 닫으면 AGV 제어 노드 · 마커 노드
(카메라) · robot_state_publisher 가 PLC · 카메라를 쥔 채 남아, 다시 켜면 「누군가 잡고 있다」가 됐다.

패널은 ROS 노드 `steer_agv_operator_ui` 를 띄우고 창을 닫으면 내린다. 이 스크립트는 그 노드가 나타난 뒤
사라지면(두 번 연속 확인) 끝난다 — run_agv_test_plc.sh 가 그걸 보고 런치 전체를 내린다.
"""

import sys

import rclpy
from rclpy.executors import ExternalShutdownException

PANEL_NODE = "steer_agv_operator_ui"
POLL_S = 1.0
GONE_CHECKS = 2


def main() -> int:
    rclpy.init()
    node = rclpy.create_node("smr_agv_panel_watch")
    seen = False
    missing = 0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=POLL_S)
            present = PANEL_NODE in node.get_node_names()
            if present:
                if not seen:
                    print("   (조작 패널 확인 — 패널 창을 닫으면 AGV 제어 노드 · 마커 노드도 내립니다)", flush=True)
                seen, missing = True, 0
            elif seen:
                missing += 1
                if missing >= GONE_CHECKS:
                    print("== 조작 패널 창이 닫혔습니다 — AGV 제어 노드 · 마커 노드를 내립니다.", flush=True)
                    return 0
    except (KeyboardInterrupt, ExternalShutdownException):
        return 1                              # 실행 스크립트가 정리하며 끝냈다
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 1


if __name__ == "__main__":
    sys.exit(main())
