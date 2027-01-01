#!/bin/bash
# Start dataset v7 on GitHub's free runners (cloud/github/README.md).
#   bash cloud/github/start.sh smoke [branch]    # ~1¼ h: do this first
#   bash cloud/github/start.sh full  [branch]    # needs a full known-cases pass for this code:
#                                                  the smoke run's, or one made here
#   bash cloud/github/start.sh exam  [branch]    # V7GEXAM, ~21 h: once, on the frozen detector. Same condition
# Runs the code on GitHub (branch, default main), not the files here: push first.
set -e; cd "$(dirname "$0")/../.."
mode=${1:-smoke}; ref=${2:-main}; passed=""
case $mode in smoke|full|exam) ;; *) echo "smoke, full or exam"; exit 1 ;; esac
if [ "$mode" = exam ]; then        # a second look at the same modules is no exam any more
  before=$(gh run list --workflow dataset.yml --limit 100 --json databaseId,displayTitle --jq '.[] | select(.displayTitle == "V7GEXAM") | .databaseId')
  if [ -n "$before" ]; then
    echo "The exam was started before: run $before. Broken jobs: \"Re-run failed jobs\" on its page (the same code and modules)."
    exit 1
  fi
fi
if [ "$mode" != smoke ]; then
  check() { ~/motobat/venv/bin/python defectgen/known_cases/run.py --check; }
  if ! check > /dev/null; then       # not passed here: did the newest smoke run pass, for this code?
    got=$(mktemp -d)
    for id in $(gh run list --workflow dataset.yml --limit 5 --json databaseId --jq '.[].databaseId'); do
      gh run download "$id" --name all-known-cases --dir "$got/$id" 2> /dev/null || continue
      [ -f "$got/$id/LAST_PASS.json" ] && { mkdir -p data/known_cases_runs; cp "$got/$id/LAST_PASS.json" data/known_cases_runs/; }
      break
    done
    rm -rf "$got"
  fi
  check                              # stops here if not passed
  passed=$(python3 -c "import json; print(json.load(open('data/known_cases_runs/LAST_PASS.json'))['code'])")
fi
gh workflow run dataset.yml --ref "$ref" -f mode="$mode" -f passed_code="$passed"
echo "started ($mode, $ref). Watch it: https://github.com/$(gh repo view --json nameWithOwner --jq .nameWithOwner)/actions"
