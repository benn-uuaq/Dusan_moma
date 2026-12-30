"""``python -m smr_operator_ui_opengl [--demo]``."""

from __future__ import annotations

import os
import sys
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

# GPU 가 없는 PC 는 CPU 가 그린다(Mesa llvmpipe) — 코어를 다 쓰지 않게 막아 로봇 · 차량 노드 몫을 남긴다.
os.environ.setdefault("LP_NUM_THREADS", str(min(4, max(2, (os.cpu_count() or 2) // 3))))

from smr_operator_ui_opengl.app import main  # noqa: E402

raise SystemExit(main())
