"""编译真实时间戳实现，以可控 DWT 替身验证换算和忙等退出条件。"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
args = parser.parse_args()
compiler = shutil.which(args.cxx)
if compiler is None:
    parser.error("找不到本机 C++ 编译器，请用 --cxx 指定 MinGW g++.exe")
root = Path(__file__).resolve().parents[1]
output = root / "build/host_tests/timestamp"
output.mkdir(parents=True, exist_ok=True)
environment = os.environ.copy()
environment["PATH"] = str(Path(compiler).parent) + os.pathsep + environment.get("PATH", "")
module = root / "User_File/System/Timestamp"
flags = ["-Wall", "-Wextra", "-Werror", "-O0", "-g", "-I" + str(module)]
c_object = output / "timestamp_c.o"
# 先按 C 语言编译，仅提供公开头文件目录，确认头文件不依赖 CMSIS。
subprocess.run([compiler, "-x", "c", "-std=c11"] + flags + ["-c",
               str(root / "tests/test_timestamp_c.c"), "-o", str(c_object)],
               check=True, env=environment)
executable = output / ("timestamp_selftest.exe" if os.name == "nt" else "timestamp_selftest")
command = [compiler, "-std=c++17"] + flags + ["-I" + str(root / "tests/timestamp_host"),
           str(root / "tests/test_timestamp.cpp"), str(module / "sys_timestamp.cpp"),
           str(c_object), "-o", str(executable)]
subprocess.run(command, check=True, env=environment)
subprocess.run([str(executable)], check=True, env=environment, timeout=10)
