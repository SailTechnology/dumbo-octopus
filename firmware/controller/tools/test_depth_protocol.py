import subprocess
from pathlib import Path
root=Path(__file__).resolve().parents[1]
tmp=Path(r'H:\Temp\Codex\小飞象章鱼仿生\refactor_20261130')
tmp.mkdir(parents=True,exist_ok=True)
exe=tmp/'test_depth_protocol.exe'
cc=r'C:\Users\Sail\.codex\tmp\octopus-lbm-runtime\llvm-mingw-20261006-ucrt-x86_64\bin\clang.exe'
subprocess.run([cc,'-std=c11','-Wall','-Wextra','-Werror','-I',str(root/'include'),str(root/'tests/test_depth_protocol.c'),str(root/'main/depth_i2c_protocol.c'),'-o',str(exe)],check=True)
subprocess.run([str(exe)],check=True)
