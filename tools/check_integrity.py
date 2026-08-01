#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""仓库完整性检查 —— 删除/移动任何文件后必须跑一遍。

起因:曾把 patrol_control.py 归档到 attic/,而现役 unitree_safe_cmd_node.py
     依赖它的三个函数,移走后 safe 节点 ImportError,狗完全无法启动。
     当时的判断依据是"仅被 waypoint_follower(未部署)import",漏查了 safe 节点。

用法:  python3 tools/check_integrity.py     (在仓库根目录)
退出码: 0 = 全通过,1 = 有断裂
"""
import ast, io, os, re, glob, sys

PKG = "src/go2_fastlio_patrol/go2_fastlio_patrol"
bad = []

def scan_py_imports():
    out = []
    for root, _, fs in os.walk("."):
        if any(x in root for x in ('.git', '__pycache__', 'attic')):
            continue
        for f in fs:
            if not f.endswith(".py") or '.bak' in f or '.before_' in f:
                continue
            p = os.path.join(root, f)
            try:
                tree = ast.parse(io.open(p, errors='ignore').read())
            except Exception:
                continue
            for n in ast.walk(tree):
                if isinstance(n, ast.ImportFrom) and n.level == 1 and n.module:
                    if not os.path.exists(os.path.join(os.path.dirname(p), n.module + ".py")):
                        out.append((p, "." + n.module))
                elif isinstance(n, ast.ImportFrom) and n.module \
                        and n.module.startswith("go2_fastlio_patrol."):
                    m = n.module.split(".", 1)[1]
                    if not os.path.exists(os.path.join(PKG, m + ".py")):
                        out.append((p, n.module))
    return out

def scan_setup_entries():
    out = []
    t = io.open("src/go2_fastlio_patrol/setup.py", errors='ignore').read()
    for name, mod in re.findall(r"'(\w+) = go2_fastlio_patrol\.(\w+):main'", t):
        if not os.path.exists(os.path.join(PKG, mod + ".py")):
            out.append(("setup.py", "%s → %s.py" % (name, mod)))
    return out

def scan_saas_scripts():
    out = []
    t = io.open("scripts/go2_saas_agent.py", errors='ignore').read()
    for r in sorted(set(re.findall(r'scripts/([A-Za-z0-9_.-]+\.(?:py|sh))', t))):
        if not os.path.exists("scripts/" + r):
            out.append(("go2_saas_agent.py", "scripts/" + r))
    return out

def scan_shell_refs():
    out = []
    for p in glob.glob("scripts/*.sh"):
        t = io.open(p, errors='ignore').read()
        for r in set(re.findall(
                r'(?:WS|\$\{WS\})[/}]*(?:/)?scripts/([A-Za-z0-9_.-]+\.(?:py|sh))', t)):
            if not os.path.exists("scripts/" + r):
                out.append((p, "scripts/" + r))
    return out

def scan_cmake():
    out = []
    for p in glob.glob("src/*/CMakeLists.txt") + glob.glob("cpp_tools/*/CMakeLists.txt"):
        t = io.open(p, errors='ignore').read()
        for s in re.findall(
                r'(?:add_executable|add_library)\s*\([^)]*?'
                r'((?:src|include)/[A-Za-z0-9_./-]+\.(?:cpp|c|cc))', t):
            if not os.path.exists(os.path.join(os.path.dirname(p), s)):
                out.append((p, s))
    return out

def scan_tests():
    out = []
    for p in glob.glob("src/*/test/*.py"):
        t = io.open(p, errors='ignore').read()
        for m in re.findall(r'from go2_fastlio_patrol\.(\w+) import', t):
            if not os.path.exists(os.path.join(PKG, m + ".py")):
                out.append((p, m))
    return out

CHECKS = [
    ("Python 相对/包内 import", scan_py_imports),
    ("setup.py console_scripts", scan_setup_entries),
    ("saas 引用的 scripts/", scan_saas_scripts),
    ("shell 脚本间引用", scan_shell_refs),
    ("CMakeLists 源文件", scan_cmake),
    ("单元测试 import", scan_tests),
]

print("═══ 仓库完整性检查 ═══\n")
for name, fn in CHECKS:
    try:
        r = fn()
    except Exception as e:
        print("  ⚠️ %-28s 检查本身出错: %s" % (name, e))
        continue
    print("  %s %-28s %d 处断裂" % ("✅" if not r else "❌", name, len(r)))
    for a, b in r:
        print("       %s → %s" % (a, b))
    bad.extend(r)

print("\n合计断裂: %d" % len(bad))
sys.exit(1 if bad else 0)
