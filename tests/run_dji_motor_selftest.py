"""主机验证独立 3508/6020 协议、控制和 PID，不接入固件构建。"""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import re

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--cxx", default=os.environ.get("CXX", "g++"))
args = parser.parse_args()
compiler = shutil.which(args.cxx)
if compiler is None:
    parser.error("找不到本机 C++ 编译器，请用 --cxx 指定 MinGW g++.exe")

root = Path(__file__).resolve().parents[1]
output = root / "build" / "host_tests"
output.mkdir(parents=True, exist_ok=True)
includes = [
    "tests/host_include",
    "User_File/Device/Peripheral/Motor/DJImotor",
    "User_File/Application/DJI3508_Control",
    "User_File/Application/DJI6020_Control",
    "User_File/Middleware/BSP/CAN",
    "User_File/Middleware/Algorithm/PID",
    "User_File/System/Timestamp",
]
protocols = [
    "User_File/Device/Peripheral/Motor/DJImotor/dji3508.cpp",
    "User_File/Device/Peripheral/Motor/DJImotor/dji6020.cpp",
]
algorithms = [
    "User_File/Middleware/Algorithm/PID/alg_pid.cpp",
    "User_File/Middleware/Algorithm/PID/alg_filter_iir.cpp",
]
environment = os.environ.copy()
environment["PATH"] = str(Path(compiler).parent) + os.pathsep + environment.get("PATH", "")

def run(name, sources, definitions=(), pure_protocol=False, failure_case=False):
    executable = output / (name + (".exe" if os.name == "nt" else ""))
    paths = includes[1:2] if pure_protocol else includes
    command = [compiler, "-std=c++17", "-O0", "-g", "-Wall", "-Wextra", "-Werror"]
    command += ["-I" + str(root / path) for path in paths]
    command += ["-D" + definition for definition in definitions]
    command += [str(root / path) for path in sources] + ["-o", str(executable)]
    subprocess.run(command, check=True, env=environment)
    subprocess.run([str(executable)], check=True, env=environment)
    if failure_case:
        subprocess.run([str(executable), "registration-failure"], check=True, env=environment)


for model, source in zip(("3508", "6020"), protocols):
    run("dji" + model + "_protocol", ["tests/test_dji" + model + "_protocol.cpp", source],
        pure_protocol=True)

controls = ["User_File/Application/DJI3508_Control/dji3508_control.cpp",
            "User_File/Application/DJI6020_Control/dji6020_control.cpp"]
common = ["tests/test_dji_split.cpp"] + protocols + algorithms
run("dji_split", common + controls, failure_case=True)

# 仅替换构建目录副本的配置表，生产分组逻辑与固件源文件保持一致。
alternate = (
    (("hcan2", 8, "19.2f"), ("hcan1", 1, "19.2f"),
     ("hcan2", 1, "19.2f"), ("hcan1", 6, "19.2f")),
    (("hcan1", 5, "1.0f"), ("hcan2", 5, "1.0f"),
     ("hcan1", 1, "1.0f"), ("hcan2", 7, "1.0f")),
)
fixtures = []
for model, source, config in zip(("3508", "6020"), controls, alternate):
    text = (root / source).read_text(encoding="utf-8")
    rows = ["    {&%s, {%dU}, %s, {2.0f, 1000.0f, 0.0f, 0.001f, 16384.0f, 16384.0f}}"
            % (bus, motor_id, gear) for bus, motor_id, gear in config]
    table = ("static const Struct_DJI%s_Motor_Config Motor_Configs[] =\n{\n" % model
             + ",\n".join(rows) + "\n};")
    pattern = r"static const Struct_DJI" + model + r"_Motor_Config Motor_Configs\[\]\s*=\s*\{.*?\n\};"
    text, count = re.subn(pattern, lambda _: table, text, count=1, flags=re.S)
    if count != 1:
        raise RuntimeError("找不到配置表，无法生成跨 CAN 测试副本：" + source)
    fixture = output / ("dji" + model + "_alternate.cpp")
    fixture.write_text(text, encoding="utf-8")
    fixtures.append(fixture)
run("dji_split_alternate", common + fixtures, ("DJI_TEST_ALTERNATE_CONFIG",),
    failure_case=True)
