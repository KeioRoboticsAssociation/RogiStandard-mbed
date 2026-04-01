Import("env")
import os
import subprocess

def generate_compile_commands(source, target, env):
    # clangdが補完を出すために必要なcompile_commands.jsonを生成する。
    # C/C++拡張機能でも補完は出るが、動作が遅いのでclangd拡張機能を推奨。
    print()
    print("===== compile_commands.jsonを生成しています... =====")

    env_name = env['PIOENV']

    env.Replace(COMPILATIONDB_INCLUDE_TOOLCHAIN=True)

    subprocess.run(["pio", "run", "-e", env_name, "-t", "compiledb"])

env.AddPostAction("buildprog", generate_compile_commands)
