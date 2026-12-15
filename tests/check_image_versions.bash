#!/usr/bin/env bash
# Compare the build manifest with dpkg without running any image entrypoint.
set -euo pipefail
export LC_ALL=C
if (( $# == 0 )); then
  echo "Usage: $0 IMAGE [IMAGE ...]" >&2
  exit 2
fi
for image in "$@"; do
  id=$(docker image inspect --format '{{.Id}}' "$image")
  run=(docker run --rm --pull never --network none --entrypoint)
  manifest=$("${run[@]}" cat "$id" /package-versions.tsv)
  packages=$("${run[@]}" dpkg-query "$id" -W \
    -f='${db:Status-Status}\t${binary:Package}\t${Version}\t${Architecture}\n')
  diff -u <(sed -n 's/^installed/deb/p' <<< "$packages" | sort) \
          <(grep '^deb' <<< "$manifest" | sort)
  echo "PASS $image $id"
done
