"""使用真实 DM4310 控制/PID，验证同 ID 电机跨 CAN 隔离。"""
import argparse
import os
from pathlib import Path
import re
import shutil
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
args = parser.parse_args()
compiler = shutil.which(args.cxx)
if compiler is None:
    parser.error("找不到本机 C++ 编译器，请用 --cxx 指定 MinGW g++.exe")
root = Path(__file__).resolve().parents[1]
output = root / "build" / "host_tests"
output.mkdir(parents=True, exist_ok=True)

# 只在构建目录副本中替换配置表，不向固件配置添加测试电机。
source = root / "User_File/Application/DM4310_Control/dm4310_control.cpp"
text = source.read_text(encoding="utf-8")
table = """static const Struct_DM4310_Motor_Config Motor_Configs[] =
{
    {&hcan1, {0x05U, 0x15U, 12.5f, 30.0f, 10.0f},
        {0.05f, 0.0f, 0.0f, 0.001f, 10.0f, 10.0f}},
    {&hcan2, {0x05U, 0x15U, 12.5f, 30.0f, 10.0f},
        {0.1f, 0.0f, 0.0f, 0.001f, 10.0f, 10.0f}}
};"""
pattern = r"static const Struct_DM4310_Motor_Config Motor_Configs\[\]\s*=\s*\{.*?\n\};"
text, count = re.subn(pattern, lambda _: table, text, count=1, flags=re.S)
if count != 1:
    raise RuntimeError("找不到 DM4310 配置表，无法生成跨 CAN 测试副本")
fixture = output / "dm4310_cross_can.cpp"
fixture.write_text(text, encoding="utf-8")

includes = ["tests/host_include", "User_File/Application/DM4310_Control",
            "User_File/Device/Peripheral/Motor/DMotor", "User_File/Middleware/BSP/CAN",
            "User_File/Middleware/Algorithm/PID", "User_File/System/Timestamp"]
sources = ["tests/test_dm4310_can.cpp", fixture,
           "User_File/Device/Peripheral/Motor/DMotor/dm4310.cpp",
           "User_File/Middleware/Algorithm/PID/alg_pid.cpp",
           "User_File/Middleware/Algorithm/PID/alg_filter_iir.cpp"]
executable = output / ("dm4310_selftest.exe" if os.name == "nt" else "dm4310_selftest")
command = [compiler, "-std=c++17", "-O0", "-g", "-Wall", "-Wextra", "-Werror"]
command += ["-I" + str(root / path) for path in includes]
command += [str(root / path) for path in sources] + ["-o", str(executable)]
environment = os.environ.copy()
environment["PATH"] = str(Path(compiler).parent) + os.pathsep + environment.get("PATH", "")
subprocess.run(command, check=True, env=environment)
subprocess.run([str(executable)], check=True, env=environment)
