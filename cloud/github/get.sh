#!/bin/bash
# Download a finished run's merged results:  bash cloud/github/get.sh [RUN_ID]   (default: the newest run)
# -> data/dataset_v4g_<run id>/{s1,s0,logs}. Never writes into another dataset's folder.
set -e; cd "$(dirname "$0")/../.."
id=${1:-$(gh run list --workflow dataset.yml --limit 1 --json databaseId --jq '.[0].databaseId')}
to=data/dataset_v4g_$id
[ -e "$to" ] && { echo "$to exists already"; exit 1; }
gh run download "$id" --name dataset-v4g --dir "$to"
echo "-> $to. Compare with the laptop:  python3 cloud/github/compare.py data/dataset_v4 $to/s1"
