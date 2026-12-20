"""Resolve one explicit Raven version branch or the latest stable release."""
import json
import os
from pathlib import Path
import re
import subprocess


def api(endpoint):
    return json.loads(subprocess.check_output(
        ["gh", "api", "repos/raven-analog/raven/" + endpoint], text=True))


def version_key(version):
    if not re.fullmatch(r"[0-9]+(?:\.[0-9]+){2,3}", version):
        raise ValueError(f"Expected a numeric Raven version, got {version!r}")
    return tuple(map(int, version.split(".")))


def resolve(current, branch):
    if branch:
        if not branch.startswith("v"):
            raise ValueError("Choose a Raven version branch, e.g. v0.1.9.2")
        version = branch[1:]
        version_key(version)
        commit = api("branches/" + branch)["commit"]["sha"]
    else:
        latest = api("releases/latest")
        if latest["draft"] or latest["prerelease"]:
            raise ValueError("Expected a published stable release")
        tag = latest["tag_name"]
        version = tag.removeprefix("v")
        if version_key(version) < version_key(current["version"]):
            print(f"Skipping older Raven release {tag}")
            return
        commit = api("commits/refs/tags/" + tag)["sha"]
        if commit == current["commit"] and version == current["version"]:
            print("Already synced")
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
