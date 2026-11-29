#!/usr/bin/env bash
# 全仓库 C++ 统一格式化：Allman 大括号 + 2 空格缩进（配置见仓库根 .clang-format）
#
# 普通 .cpp/.hpp/.h 直接交给 clang-format；
# .inc 是“类体片段”（被 #include 进 class 内部），单独格式化会把成员缩进归零，
# 因此先包一层临时 class、格式化后再剥掉外壳，保证缩进仍是类成员级别。
#
# 用法：tools/format_cpp.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
STYLE="$ROOT/.clang-format"

if ! command -v clang-format >/dev/null 2>&1; then
    echo "clang-format 未安装：apt install clang-format 或 pip install clang-format" >&2
    exit 1
fi
if [[ ! -f "$STYLE" ]]; then
    echo "缺少 $STYLE" >&2
    exit 1
fi

mapfile -t files < <(find "$ROOT/src" -type f \( -name '*.cpp' -o -name '*.hpp' -o -name '*.h' \) | sort)
printf 'clang-format %s 处理 %d 个源文件...\n' "$(clang-format --version)" "${#files[@]}"
clang-format --style=file:"$STYLE" -i "${files[@]}"

python3 - "$ROOT" "$STYLE" <<'PY'
import pathlib
import subprocess
import sys

root, style = pathlib.Path(sys.argv[1]), sys.argv[2]
incs = sorted(root.joinpath("src").rglob("*.inc"))
changed = 0
for path in incs:
    original = path.read_text(encoding="utf-8")
    # 片段本身是类体内容（成员缩进 2），先整体缩进 2 再包进 class，
    # 这样注释块等 clang-format 不重排的部分也能保持对齐。
    indented = "\n".join(
        ("  " + line) if line.strip() else line for line in original.splitlines()
    )
    wrapped = path.with_suffix(".inc.fmt.cpp")
    wrapped.write_text("class __IncWrapper\n{\n" + indented + "\n};\n", encoding="utf-8")
    try:
        subprocess.run(
            ["clang-format", f"--style=file:{style}", "-i", str(wrapped)], check=True
        )
        lines = wrapped.read_text(encoding="utf-8").splitlines()
        # 剥掉：第 1 行 class 声明、第 2 行 '{'、末尾 '\n};'
        body = lines[2:]
        while body and body[-1].strip() in ("", "};"):
            body.pop()
        result = "\n".join(body) + "\n"
        if result != original:
            path.write_text(result, encoding="utf-8")
            changed += 1
    finally:
        wrapped.unlink(missing_ok=True)

print(f"类片段文件 .inc：{len(incs)} 个，实际改写 {changed} 个")
PY

echo "格式化完成。"
