#!/bin/bash
# Start dataset v6 on GitHub's free runners (cloud/github/README.md).
#   bash cloud/github/start.sh smoke [branch]    # ~1-2 h: do this first
#   bash cloud/github/start.sh full  [branch]    # needs a full known-cases pass for this code:
#                                                  the smoke run's, or one made here
# Runs the code on GitHub (branch, default main), not the files here: push first.
set -e; cd "$(dirname "$0")/../.."
mode=${1:-smoke}; ref=${2:-main}; passed=""
case $mode in smoke|full) ;; *) echo "smoke or full"; exit 1 ;; esac
if [ "$mode" = full ]; then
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
