"""Compile the production CAN BSP against controlled host HAL boundaries."""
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
    parser.error("C++ compiler not found; specify --cxx")
root = Path(__file__).resolve().parents[1]
output = root / "build" / "host_tests"
output.mkdir(parents=True, exist_ok=True)
executable = output / ("can_selftest.exe" if os.name == "nt" else "can_selftest")
command = [compiler, "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror"]
command += ["-I" + str(root / p) for p in
            ["tests/can_host", "User_File/Middleware/BSP/CAN"]]
command += [str(root / p) for p in
            ["tests/test_can.cpp", "User_File/Middleware/BSP/CAN/bsp_can.cpp"]]
command += ["-o", str(executable)]
environment = os.environ.copy()
environment["PATH"] = str(Path(compiler).parent) + os.pathsep + environment.get("PATH", "")
subprocess.run(command, check=True, env=environment)
# Each process starts with a fresh production registry and bus-off history.
for scenario in ["init", "receive", "transmit", "errors", "service"]:
    subprocess.run([str(executable), scenario], check=True, env=environment)
