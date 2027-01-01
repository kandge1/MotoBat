#!/bin/bash
# Download a finished run's merged results:  bash cloud/github/get.sh [RUN_ID]   (default: the newest run)
# -> data/dataset_v7g_<run id>/{s1,logs,validation}, the exam's result in exam.md. Never writes into another dataset's folder.
set -e; cd "$(dirname "$0")/../.."
id=${1:-$(gh run list --workflow dataset.yml --limit 1 --json databaseId --jq '.[0].databaseId')}
to=data/dataset_v7g_$id
[ -e "$to" ] && { echo "$to exists already"; exit 1; }
gh run download "$id" --name dataset-v7g --dir "$to"
echo "-> $to"
