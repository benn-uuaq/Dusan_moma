"""원통 상단면 태스크 2판(센서 · 논센서)을 만든다 — 임시판(홀더 치수 확정 전).

옆면 3점까지는 스캔 태스크와 같은 스크립트를 쓰고, 그 뒤는 dus8_top_* 를 붙인다. 태스크 머리말(설치 · 로봇
정보)은 dusan_v8.task 에서 그대로 가져온다.

    python3 tools/make_top_task.py       # 두 판 다시 만들기
    python3 tools/sync_task_cache.py     # 그다음 캐시 채우기
"""
import pathlib
import re
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parent.parent
S, N = "scripts", "scripts_nosensor"
# (새 태스크, 옆면 측정 · init 의 폴더). dus8_top_* · leave_home · go_home 은 두 판이 scripts 를 같이 쓴다.
BUILDS = (("dusan_v8_top", S), ("dusan_v8_top_nosensor", N))


def before_loop(side):
    return [f"{side}/dus8_init", f"{S}/dus8_top_set", f"{S}/dus8_leave_home", f"{side}/dus8_move_start",
            f"{side}/dus8_probe_c", f"{side}/dus8_move_start", f"{side}/dus8_probe_r",
            f"{side}/dus8_move_start_waypoint", f"{side}/dus8_probe_l", f"{S}/dus8_top_goto_zero"]


class Numbers:
    def __init__(self):
        self.n = 0

    def node(self, rel):
        self.n += 1
        name = rel.split("/")[1]
        return (f'<FolderNode display="{self.n} {name}" isHideSubtree="false" typeName="Folder">\n'
                f'  <ScriptNode scriptType="FILE_TYPE" typeName="Script">\n'
                f'    <cachedFileContents></cachedFileContents>\n'
                f'    <scriptFile pathRootType="TASK_PATH" path="Dusan/dusan_v8/{rel}.script"/>\n'
                f'  </ScriptNode>\n'
                f'</FolderNode>\n')


def expr(text):
    esc = {"<": "&lt;", ">": "&gt;", "&": "&amp;"}
    return "<Expression>" + "".join(f'<ExpressionCharCell char="{esc.get(c, c)}"/>' for c in text) + "</Expression>"


def if_node(cond, body):
    return (f'<IfNode checkExpressionContinuous="false" typeName="If">\n{expr(cond)}\n<children>\n{body}'
            f'</children>\n</IfNode>\n')


for name, side in BUILDS:
    src = (ROOT / "dusan_v8.task").read_text(encoding="utf-8")
    head = src[:src.index(">", src.index("<MainTask")) + 1]
    head = re.sub(r'<EliTask name="[^"]*"', f'<EliTask name="{name}"', head, count=1)
    num = Numbers()
    body = "".join(num.node(rel) for rel in before_loop(side))
    loop = f'<ScriptNode scriptType="LINE_TYPE" typeName="Script">\n{expr("pass_done=0")}\n</ScriptNode>\n'
    # 윗면은 옆면과 같은 호 한 줄 — 높이로만 누르므로 눌림 보정이 없는 논센서 pass 를 두 판이 같이 쓴다.
    loop += if_node("row_idx<rows and dir_sign>0 and pass_done==0", num.node(f"{N}/dus8_pass_r"))
    loop += if_node("row_idx>=rows", num.node(f"{S}/dus8_top_finish") + num.node(f"{S}/dus8_go_home")
                    + '<HaltNode typeName="Halt"/>\n')
    body += ('<LoopNode type="LOOP_X_TIMES" loopCount="200" isCheckConditionInSeparateThread="false" '
             'isPostTestLoop="false" typeName="Loop">\n'
             '<TaskVariable name="Loop_1" type="Loop" prefersPersistentValue="false" favorite="false" describe=""/>\n'
             f'<Expression/>\n<children>\n{loop}</children>\n</LoopNode>\n<HaltNode typeName="Halt"/>\n')
    out = f"{head}\n{body}</MainTask>\n</EliTask>\n"
    ET.fromstring(out)
    (ROOT / f"{name}.task").write_text(out, encoding="utf-8")
    print(f"{name}.task  노드 {num.n}개")
