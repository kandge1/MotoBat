#!/bin/bash
# Download a finished run's merged results:  bash cloud/github/get.sh [RUN_ID]   (default: the newest run)
# -> data/dataset_v5g_<run id>/{s1,logs,validation}. Never writes into another dataset's folder.
set -e; cd "$(dirname "$0")/../.."
id=${1:-$(gh run list --workflow dataset.yml --limit 1 --json databaseId --jq '.[0].databaseId')}
to=data/dataset_v5g_$id
[ -e "$to" ] && { echo "$to exists already"; exit 1; }
gh run download "$id" --name dataset-v5g --dir "$to"
echo "-> $to"
