import subprocess


def get_commit():
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--short=7", "HEAD"],
            stderr=subprocess.DEVNULL,
        ).decode().strip()
    except Exception:
        return "unknown"


Import("env")
env.Append(BUILD_FLAGS=[f'-D BUILD_COMMIT=\\"{get_commit()}\\"'])
