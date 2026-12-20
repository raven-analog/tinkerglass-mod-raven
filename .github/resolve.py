"""Resolve the Raven commit to mirror: raven/main by default, or one explicit version branch."""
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


def main_version(commit):
    """The version branch whose pull request put this commit on main, else the latest release."""
    for pr in api(f"commits/{commit}/pulls"):
        m = VERSION_BRANCH.fullmatch(pr["head"]["ref"])
        if pr.get("merged_at") and pr["base"]["ref"] == "main" and m:
            return m.group(1)
    return api("releases/latest")["tag_name"].removeprefix("v")


def resolve(current, branch):
    if branch:
        m = VERSION_BRANCH.fullmatch(branch)
        if not m:
            raise ValueError("Choose a Raven version branch, e.g. v0.1.9.2")
        commit, version = api("branches/" + branch)["commit"]["sha"], m.group(1)
    else:
        commit = api("commits/main")["sha"]
        if commit == current["commit"]:
            print("Already synced with raven/main")
            return
        if not has_exporter(commit):
            print(f"raven/main@{commit[:7]} has no {EXPORTER} yet; keeping the current mirror")
            return
        version = main_version(commit)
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
