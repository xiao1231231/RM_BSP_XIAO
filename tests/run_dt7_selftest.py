"""编译真实 DT7 驱动，仅替换 UART、时间与 CMSIS 边界。"""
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
output = root / "build" / "host_tests" / "dt7"
output.mkdir(parents=True, exist_ok=True)
(output / "usart.h").write_text(
    '#pragma once\n#include "main.h"\n'
    'extern "C" { extern UART_HandleTypeDef huart3; }\n', encoding="utf-8")
executable = output / ("dt7_selftest.exe" if os.name == "nt" else "dt7_selftest")
includes = [output, root / "tests/host_include",
            root / "User_File/Device/Peripheral/Remote/DT7",
            root / "User_File/Middleware/BSP/UART", root / "User_File/System/Timestamp"]
sources = [root / "tests/test_dt7.cpp", root / "User_File/Device/Peripheral/Remote/DT7/dt7.cpp"]
command = [compiler, "-std=c++17", "-O0", "-g", "-Wall", "-Wextra", "-Werror"]
command += ["-I" + str(path) for path in includes]
command += [str(path) for path in sources] + ["-o", str(executable)]
environment = os.environ.copy()
environment["PATH"] = str(Path(compiler).parent) + os.pathsep + environment.get("PATH", "")
subprocess.run(command, check=True, env=environment)
subprocess.run([str(executable)], check=True, env=environment)
