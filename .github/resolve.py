"""Resolve the Raven commit to mirror: the latest stable release by default, or one version branch."""
import json
import os
from pathlib import Path
import re
import subprocess

EXPORTER = "host/raven_analog/tg_mod.py"
VERSION_BRANCH = re.compile(r"v([0-9]+(?:\.[0-9]+){2,3})")


def api(endpoint):
    return json.loads(subprocess.check_output(
        ["gh", "api", "repos/raven-analog/raven/" + endpoint], text=True))


def has_exporter(commit):
    try:
        api(f"contents/{EXPORTER}?ref={commit}")
    except subprocess.CalledProcessError:
        return False
    return True


def version_key(version):
    return tuple(map(int, version.split(".")))


def resolve(current, branch):
    if branch:
        m = VERSION_BRANCH.fullmatch(branch)
        if not m:
            raise ValueError("Choose a Raven version branch, e.g. v0.1.09.2")
        commit, version = api("branches/" + branch)["commit"]["sha"], m.group(1)
    else:
        latest = api("releases/latest")
        if latest["draft"] or latest["prerelease"]:
            raise ValueError("Expected a published stable release")
        tag = latest["tag_name"]
        m = VERSION_BRANCH.fullmatch(tag)
        if not m:
            raise ValueError(f"Unexpected Raven release tag {tag!r}")
        version = m.group(1)
        if version_key(version) < version_key(current["version"]):
            print(f"Skipping older Raven release {tag}")
            return
        commit = api("commits/refs/tags/" + tag)["sha"]
        if commit == current["commit"]:
            print(f"Already synced with Raven {tag}")
            return
        if not has_exporter(commit):
            print(f"Raven {tag} has no {EXPORTER}; keeping the current mirror")
            return
    if not re.fullmatch("[0-9a-f]{40}", commit):
        raise ValueError("Invalid source revision")
    print(f"Selected Raven {version} at {commit}")
    return commit, version


if __name__ == "__main__":
    selected = resolve(json.loads(Path("SOURCE.json").read_text()), os.environ.get("BRANCH", ""))
    if selected:
        with open(os.environ["GITHUB_OUTPUT"], "a") as out:
            print("commit=" + selected[0], file=out)
            print("version=" + selected[1], file=out)
