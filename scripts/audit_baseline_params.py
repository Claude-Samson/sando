#!/usr/bin/env python3
"""Phase 0 自动化基线一致性与参数冻结校验脚本（纯 Python 3 标准库，零第三方依赖）。

校验内容：
1. 上游基线 SHA 与原版源码（include/、src/、config/、CMakeLists.txt）零侵入；
2. docs/phase0_frozen_baseline_params.yaml 中每项参数的 sim_yaml / hw_yaml / cpp_default
   与 config/sando.yaml、config/sando_hw_quadrotor.yaml 及源码 declare_parameter 行精确一致；
3. docs/phase0_code_paper_audit.md 引用的所有 相对路径:行号 均真实存在且未越界；
4. 关键 P0/P1 基线事实锚点与当前源码一致，确保审计报告与源码零漂移。
"""

from __future__ import annotations

import ast
import math
import pathlib
import re
import subprocess
import sys
from typing import Any

REPO_ROOT = pathlib.Path(__file__).resolve().parent.parent


def strip_yaml_comment(raw: str) -> str:
    in_single = False
    in_double = False
    for idx, ch in enumerate(raw):
        if ch == "'" and not in_double:
            in_single = not in_single
        elif ch == '"' and not in_single:
            in_double = not in_double
        elif ch == "#" and not in_single and not in_double:
            return raw[:idx].rstrip()
    return raw.rstrip()


def parse_scalar(text: str) -> Any:
    s = text.strip()
    if s == "true":
        return True
    if s == "false":
        return False
    if (s.startswith('"') and s.endswith('"')) or (s.startswith("'") and s.endswith("'")):
        return s[1:-1]
    if s.startswith("[") and s.endswith("]"):
        inner = s[1:-1].strip()
        if not inner:
            return []
        return [parse_scalar(part) for part in inner.split(",")]
    try:
        if "." in s or "e" in s.lower():
            return float(s)
        return int(s)
    except ValueError:
        return s


def parse_ros_yaml(path: pathlib.Path) -> dict[str, Any]:
    params: dict[str, Any] = {}
    in_params = False
    for line in path.read_text(encoding="utf-8").splitlines():
        cleaned = strip_yaml_comment(line)
        if not cleaned.strip():
            continue
        if cleaned.strip() == "ros__parameters:":
            in_params = True
            continue
        if not in_params:
            continue
        match = re.match(r"^\s+([A-Za-z0-9_]+)\s*:\s*(.*)$", cleaned)
        if match:
            key, val = match.group(1), match.group(2)
            params[key] = parse_scalar(val)
    return params


def parse_frozen_yaml(path: pathlib.Path) -> tuple[dict[str, Any], dict[str, dict[str, Any]]]:
    baseline: dict[str, Any] = {}
    parameters: dict[str, dict[str, Any]] = {}
    section = ""
    current_param = ""

    for line in path.read_text(encoding="utf-8").splitlines():
        cleaned = strip_yaml_comment(line)
        if not cleaned.strip():
            continue
        indent = len(cleaned) - len(cleaned.lstrip(" "))
        stripped = cleaned.strip()

        if indent == 0 and stripped.endswith(":"):
            section = stripped[:-1]
            current_param = ""
            continue

        if section == "baseline" and indent == 2 and ":" in stripped and not stripped.startswith("-"):
            k, v = stripped.split(":", 1)
            if v.strip():
                baseline[k.strip()] = parse_scalar(v)
        elif section == "parameters":
            if indent == 2 and stripped.endswith(":"):
                current_param = stripped[:-1]
                parameters[current_param] = {}
            elif indent == 4 and current_param and ":" in stripped:
                k, v = stripped.split(":", 1)
                parameters[current_param][k.strip()] = parse_scalar(v)

    return baseline, parameters


def values_equal(a: Any, b: Any) -> bool:
    if isinstance(a, bool) or isinstance(b, bool):
        return isinstance(a, bool) and isinstance(b, bool) and a == b
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return math.isclose(float(a), float(b), rel_tol=1e-9, abs_tol=1e-9)
    if isinstance(a, list) and isinstance(b, list):
        return len(a) == len(b) and all(values_equal(x, y) for x, y in zip(a, b))
    return a == b


def extract_cpp_default(cpp_line: str) -> Any:
    """从 ROS 2 declare_parameter(...) 语句解析 C++ 默认值。"""
    # 处理 std::vector<...>{...}
    vec_match = re.search(r"\{([^{}]+)\}", cpp_line)
    if vec_match:
        parts = [p.strip().rstrip("fF") for p in vec_match.group(1).split(",")]
        return [parse_scalar(p) for p in parts]

    # 处理 declare_parameter("name", default_val) 或 declare_parameter<T>("name", default_val)
    arg_match = re.search(r'declare_parameter(?:<[^>]+>)?\s*\(\s*"[^"]+"\s*,\s*([^)]+)\)', cpp_line)
    if not arg_match:
        return None
    raw = arg_match.group(1).strip()
    if raw.startswith("std::string(") and raw.endswith(")"):
        raw = raw[len("std::string(") : -1].strip()
    if raw.endswith(("f", "F")) and not raw.startswith('"'):
        raw = raw[:-1]
    try:
        if raw in ("true", "false"):
            return raw == "true"
        return ast.literal_eval(raw)
    except (SyntaxError, ValueError):
        return parse_scalar(raw)


def check_git_baseline(expected_sha: str, errors: list[str]) -> None:
    ancestor_rc = subprocess.run(
        ["git", "merge-base", "--is-ancestor", expected_sha, "HEAD"],
        cwd=REPO_ROOT,
        check=False,
    ).returncode
    if ancestor_rc != 0:
        errors.append(f"上游基线 SHA {expected_sha} 不是当前 HEAD 的祖先")
        return

    touched = subprocess.check_output(
        ["git", "diff", "--name-only", expected_sha, "HEAD", "--", "include/", "src/", "config/", "CMakeLists.txt"],
        cwd=REPO_ROOT,
        text=True,
    ).strip()
    if touched:
        errors.append(f"检测到原版核心文件相对上游基线 {expected_sha[:7]} 被修改（违反零侵入约束）:\n{touched}")


def check_parameters(
    frozen_params: dict[str, dict[str, Any]],
    sim_yaml: dict[str, Any],
    hw_yaml: dict[str, Any],
    errors: list[str],
) -> int:
    checked = 0
    for name, spec in frozen_params.items():
        checked += 1
        if name not in sim_yaml:
            errors.append(f"[sim_yaml] 缺少参数 {name}")
        elif not values_equal(spec["sim_yaml"], sim_yaml[name]):
            errors.append(
                f"[sim_yaml] {name} 不一致: 冻结={spec['sim_yaml']!r}, 实际={sim_yaml[name]!r}"
            )

        if name not in hw_yaml:
            errors.append(f"[hw_yaml] 缺少参数 {name}")
        elif not values_equal(spec["hw_yaml"], hw_yaml[name]):
            errors.append(
                f"[hw_yaml] {name} 不一致: 冻结={spec['hw_yaml']!r}, 实际={hw_yaml[name]!r}"
            )

        src_ref = str(spec["cpp_source"])
        rel_path, line_str = src_ref.rsplit(":", 1)
        line_no = int(line_str)
        src_file = REPO_ROOT / rel_path
        if not src_file.is_file():
            errors.append(f"[cpp_source] 文件不存在: {src_ref}")
            continue
        lines = src_file.read_text(encoding="utf-8").splitlines()
        if not (1 <= line_no <= len(lines)):
            errors.append(f"[cpp_source] 行号越界: {src_ref} (总行数 {len(lines)})")
            continue
        # 仅在声明跨行（未以 ");" 结尾）时合并后续行，防止行号偏移漏检
        first_line = lines[line_no - 1].strip()
        if ");" in first_line:
            snippet = first_line
        else:
            snippet = " ".join(l.strip() for l in lines[line_no - 1 : min(len(lines), line_no + 2)])
        if f'"{name}"' not in snippet:
            errors.append(f"[cpp_source] {src_ref} 未命中参数名 {name!r}: {lines[line_no - 1]!r}")
            continue
        cpp_val = extract_cpp_default(snippet)
        if not values_equal(spec["cpp_default"], cpp_val):
            errors.append(
                f"[cpp_default] {name} ({src_ref}) 不一致: 冻结={spec['cpp_default']!r}, 实际={cpp_val!r}"
            )
    return checked


def check_audit_citations(audit_md: pathlib.Path, errors: list[str]) -> int:
    text = audit_md.read_text(encoding="utf-8")
    pattern = re.compile(
        r"`((?:src|include|config|benchmarking|scripts|launch)/[A-Za-z0-9_./-]+|CMakeLists\.txt):(\d+)(?:-(\d+))?`"
    )
    count = 0
    for match in pattern.finditer(text):
        count += 1
        rel_path = match.group(1)
        start_line = int(match.group(2))
        end_line = int(match.group(3)) if match.group(3) else start_line
        target = REPO_ROOT / rel_path
        if not target.is_file():
            errors.append(f"[citation] 文件不存在: {rel_path}")
            continue
        total = len(target.read_text(encoding="utf-8").splitlines())
        if start_line < 1 or end_line < start_line or end_line > total:
            errors.append(
                f"[citation] 行号无效或越界: {rel_path}:{start_line}-{end_line} (总行数 {total})"
            )
    return count


def check_p0_anchors(errors: list[str]) -> int:
    anchors = [
        ("src/sando/gurobi_solver.cpp", 4042, "getCP0(t)", "P0-1: 走廊使用 Bézier getCP0"),
        ("src/sando/obstacle_tracker_node.cpp", 492, "double t = step * prediction_dt_;", "P0-2: 累计时间步"),
        ("src/sando/obstacle_tracker_node.cpp", 548, "current_position = future_position;", "P0-2: 原地覆写导致重复积分"),
        ("src/hgp/hgp_manager.cpp", 630, "par_.obst_max_vel * traj_max_time", "P0-3: 标量速度膨胀"),
        ("src/hgp/hgp_manager.cpp", 633, "if (!(r > 0.0) || !(res > 0.0)) return;", "P0-3: r==0 提前返回漏洞"),
        ("config/sando_hw_quadrotor.yaml", 160, "obst_position_error: 0.0", "P0-4: 硬件误差缓冲为 0"),
        ("CMakeLists.txt", 14, "-ffast-math", "P1-7: 全局开启 -ffast-math"),
    ]
    for rel_path, line_no, token, desc in anchors:
        lines = (REPO_ROOT / rel_path).read_text(encoding="utf-8").splitlines()
        if line_no > len(lines) or token not in lines[line_no - 1]:
            errors.append(f"[anchor] {desc} 未在 {rel_path}:{line_no} 命中 {token!r}")
    return len(anchors)


def main() -> int:
    errors: list[str] = []

    frozen_path = REPO_ROOT / "docs/phase0_frozen_baseline_params.yaml"
    audit_path = REPO_ROOT / "docs/phase0_code_paper_audit.md"
    arch_path = REPO_ROOT / "docs/phase1_sando_core_arch.md"
    sim_yaml_path = REPO_ROOT / "config/sando.yaml"
    hw_yaml_path = REPO_ROOT / "config/sando_hw_quadrotor.yaml"

    for p in (frozen_path, audit_path, arch_path, sim_yaml_path, hw_yaml_path):
        if not p.is_file():
            errors.append(f"缺少必需文件: {p.relative_to(REPO_ROOT)}")

    if errors:
        for e in errors:
            print(f"FAIL: {e}", file=sys.stderr)
        return 1

    baseline, frozen_params = parse_frozen_yaml(frozen_path)
    sim_yaml = parse_ros_yaml(sim_yaml_path)
    hw_yaml = parse_ros_yaml(hw_yaml_path)

    check_git_baseline(str(baseline.get("upstream_main_sha", "")), errors)
    n_params = check_parameters(frozen_params, sim_yaml, hw_yaml, errors)
    n_citations = check_audit_citations(audit_path, errors)
    n_anchors = check_p0_anchors(errors)

    if errors:
        print(f"AUDIT FAILED ({len(errors)} error(s)):", file=sys.stderr)
        for e in errors:
            print(f"  - {e}", file=sys.stderr)
        return 1

    print("PHASE 0 BASELINE AUDIT PASSED")
    print(f"  - upstream_main_sha : {baseline.get('upstream_main_sha')}")
    print(f"  - original_code_diff: clean (0 files modified)")
    print(f"  - frozen_parameters : {n_params} reconciled (sim YAML + hw YAML + C++ default)")
    print(f"  - audit_citations   : {n_citations} file:line references verified")
    print(f"  - p0_source_anchors : {n_anchors} anchors verified")
    return 0


if __name__ == "__main__":
    sys.exit(main())
