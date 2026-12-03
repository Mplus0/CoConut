"""编译并运行真实chassis/protocol/PID逻辑；替换硬件，不替代Keil与台架。"""
import argparse
from pathlib import Path
import shutil
import subprocess
import tempfile


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--compiler', default=shutil.which('clang') or shutil.which('gcc'))
    parser.add_argument('--sanitize', action='store_true', help='启用地址/未定义行为检查（编译器需支持）')
    args=parser.parse_args()
    if not args.compiler:parser.error('需要主机clang或gcc')
    root=Path(__file__).resolve().parents[1]
    with tempfile.TemporaryDirectory(prefix='coconut-stm32-test-') as out:
        binary=Path(out)/'test_control'
        command=[args.compiler,'-std=c99','-Wall','-Wextra','-Werror']
        if args.sanitize:command+=['-fsanitize=address,undefined']
        command += ['-I'+str(root/'tests/stubs'),'-I'+str(root/'App'),'-I'+str(root/'Hardware')]
        command += [str(root/'App'/p) for p in ['chassis.c','protocol.c','pid.c']]
        command += [str(root/'tests/test_control.c'),'-lm','-o',str(binary)]
        subprocess.run(command,check=True)
        subprocess.run([str(binary)],check=True)

if __name__=='__main__':main()
