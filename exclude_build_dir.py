Import("env")

def skip_unwanted_builds(env, node):
    path = str(node).replace("\\", "/")

    # コンパイルを除外したいディレクトリのパスを指定
    exclude_dirs = [
        "eigen/bench",
        "eigen/test",
        "eigen/blas",
        "eigen/lapack",
        "eigen/demos",
        "eigen/unsupported",
        "eigen/doc",
        "units/unitTests"
    ]

    for dir in exclude_dirs:
        if dir in path:
            return None

    return node

env.AddBuildMiddleware(skip_unwanted_builds)
