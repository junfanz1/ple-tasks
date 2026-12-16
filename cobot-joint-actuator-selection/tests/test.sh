#!/usr/bin/env bash
# Grading entry point: scores /app/output and writes the reward to /logs/verifier/reward.txt.
set -u
mkdir -p /logs/verifier
if ! python3 /tests/grade.py --deliverables /app/output --data /tests/data --out /logs/verifier; then
  echo "0.000000" > /logs/verifier/reward.txt
  echo '{"reward": 0.0, "errors": ["grader crashed"]}' > /logs/verifier/grade.json
fi
exit 0
