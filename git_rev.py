# PlatformIO pre-script: bake `git describe` into the firmware as GIT_REV,
# so the boot banner says which commit (and whether it was dirty) is running.
import subprocess

Import("env")

try:
    rev = subprocess.check_output(
        ["git", "describe", "--always", "--dirty", "--abbrev=10"],
        cwd=env.subst("$PROJECT_DIR"), text=True).strip()
except Exception:
    rev = "unknown"

env.Append(CPPDEFINES=[("GIT_REV", env.StringifyMacro(rev))])
