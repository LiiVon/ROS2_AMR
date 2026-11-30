#!/usr/bin/env python3
"""从单一真源 config/names.yaml 生成 C++ 常量头与 Python 常量模块。

源：    src/robot_utils/config/names.yaml
产物：  src/robot_utils/include/robot_utils/config/topic_names.hpp
        src/robot_utils/include/robot_utils/config/service_names.hpp
        src/robot_utils/python/robot_utils_py/names.py

用法：
    python3 tools/gen_names.py            # 重新生成
    python3 tools/gen_names.py --check    # 只校验是否与真源一致（CI 用），不一致退出 1
"""

from __future__ import annotations

import argparse
import pathlib
import shutil
import subprocess
import sys
import tempfile

import yaml

ROOT = pathlib.Path(__file__).resolve().parent.parent
SOURCE = ROOT / "src/robot_utils/config/names.yaml"
TOPIC_HEADER = ROOT / "src/robot_utils/include/robot_utils/config/topic_names.hpp"
SERVICE_HEADER = ROOT / "src/robot_utils/include/robot_utils/config/service_names.hpp"
PY_MODULE = ROOT / "src/robot_utils/python/robot_utils_py/names.py"
STYLE = ROOT / ".clang-format"

TOPIC_DOC = """/**
 * @file topic_names.hpp
 * @brief 全项目话题名常量（常量配置层，自动生成）。
 * @details 所属包：`robot_utils`；所在层次：常量配置层。
 *
 * 这里是**话题名的唯一来源**：节点创建发布者/订阅者时应引用本文件的常量，
 * 不再手写 `"/odom"` 这类字面量（由代码评审与 `tools/check_conventions.py` 把关）。
 *
 * 生成方式：`python3 tools/gen_names.py`，真源是 `config/names.yaml`，**勿手改本文件**。
 * 命名规则：`/<域>/<名称>`，不带版本前缀与序号；常量名用 `k` + PascalCase。
 */"""

SERVICE_DOC = """/**
 * @file service_names.hpp
 * @brief 全项目服务名常量（常量配置层，自动生成）。
 * @details 所属包：`robot_utils`；所在层次：常量配置层。
 *
 * 这里是**服务名的唯一来源**：`create_service` / `create_client` 必须引用本文件常量，
 * 不再手写 `"/business/submit_order"` 这类字面量（由 `tools/check_conventions.py` 把关）。
 *
 * 生成方式：`python3 tools/gen_names.py`，真源是 `config/names.yaml`，**勿手改本文件**。
 * 本文件只放字符串、不含接口类型，因此 `robot_utils` 的依赖方向不变。
 */"""

PY_DOC = '''"""话题名/服务名常量（自动生成，勿手改）。

真源：`src/robot_utils/config/names.yaml`
生成：`python3 tools/gen_names.py`
与 C++ 侧 `topic_names.hpp` / `service_names.hpp` 一一对应，供 launch 与 Python 工具使用。
"""'''


def load() -> dict:
    with SOURCE.open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    for section in ("topics", "services"):
        if section not in data:
            raise SystemExit(f"{SOURCE}: 缺少 `{section}` 段")
    return data


def render_cpp(doc: str, namespace: str, groups: list) -> str:
    lines = [doc, "", "#pragma once", "", f"namespace {namespace}", "{"]
    for group in groups:
        lines.append("")
        lines.append(f"  // ---------------- {group['group']} ----------------")
        for item in group["items"]:
            line = f'  constexpr const char *{item["const"]} = "{item["name"]}";'
            comment = item.get("comment") or ""
            if comment:
                line += f"  // {comment}"
            lines.append(line)
    lines += ["", f"}}  // namespace {namespace}", ""]
    return "\n".join(lines)


def render_py(data: dict) -> str:
    lines = [PY_DOC, "", ""]
    for section, cls in (("topics", "topics"), ("services", "services")):
        lines.append(f"class {cls}:")
        for group in data[section]:
            lines.append(f"    # ---------------- {group['group']} ----------------")
            for item in group["items"]:
                comment = item.get("comment") or ""
                if comment:
                    lines.append(f"    # {comment}")
                lines.append(f'    {item["const"]} = "{item["name"]}"')
        lines.append("")
        lines.append("")
    lines.append("__all__ = [\"topics\", \"services\"]")
    lines.append("")
    return "\n".join(lines)


def format_cpp(path: pathlib.Path) -> None:
    clang_format = shutil.which("clang-format")
    if clang_format and STYLE.is_file():
        subprocess.run(
            [clang_format, f"--style=file:{STYLE}", "-i", str(path)], check=True
        )


def write_outputs(data: dict, out_dir: pathlib.Path) -> dict:
    topic_path = out_dir / "topic_names.hpp"
    service_path = out_dir / "service_names.hpp"
    py_path = out_dir / "names.py"
    topic_path.write_text(
        render_cpp(TOPIC_DOC, "robot_utils::topics", data["topics"]), encoding="utf-8"
    )
    service_path.write_text(
        render_cpp(SERVICE_DOC, "robot_utils::services", data["services"]),
        encoding="utf-8",
    )
    format_cpp(topic_path)
    format_cpp(service_path)
    py_path.write_text(render_py(data), encoding="utf-8")
    return {"topic": topic_path, "service": service_path, "py": py_path}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true", help="只校验，不写文件")
    args = parser.parse_args()

    data = load()
    if args.check:
        stale = []
        with tempfile.TemporaryDirectory() as tmp:
            produced = write_outputs(data, pathlib.Path(tmp))
            for key, target in (
                ("topic", TOPIC_HEADER),
                ("service", SERVICE_HEADER),
                ("py", PY_MODULE),
            ):
                if produced[key].read_text(encoding="utf-8") != target.read_text(
                    encoding="utf-8"
                ):
                    stale.append(str(target.relative_to(ROOT)))
        if stale:
            print("以下生成物与 config/names.yaml 不一致，请运行 tools/gen_names.py：")
            for item in stale:
                print("  -", item)
            return 1
        print("names.yaml 与生成物一致：topic_names.hpp / service_names.hpp / names.py")
        return 0

    TOPIC_HEADER.parent.mkdir(parents=True, exist_ok=True)
    SERVICE_HEADER.parent.mkdir(parents=True, exist_ok=True)
    PY_MODULE.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        produced = write_outputs(data, pathlib.Path(tmp))
        TOPIC_HEADER.write_text(produced["topic"].read_text(encoding="utf-8"), encoding="utf-8")
        SERVICE_HEADER.write_text(
            produced["service"].read_text(encoding="utf-8"), encoding="utf-8"
        )
        PY_MODULE.write_text(produced["py"].read_text(encoding="utf-8"), encoding="utf-8")
    topics = sum(len(g["items"]) for g in data["topics"])
    services = sum(len(g["items"]) for g in data["services"])
    print(f"已生成：topics={topics} 个，services={services} 个")
    return 0


if __name__ == "__main__":
    sys.exit(main())
