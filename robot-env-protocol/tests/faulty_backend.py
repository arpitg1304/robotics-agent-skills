"""A backend that forwards to a real one and breaks one rule of the protocol, for testing the
conformance checks themselves. Usage: faulty_backend.py <fault> <real backend argv...>"""

import json
import subprocess
import sys

fault, argv = sys.argv[1], sys.argv[2:]
real = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
calls = 0
for line in sys.stdin:
    request = json.loads(line)
    real.stdin.write(line)
    real.stdin.flush()
    response = json.loads(real.stdout.readline())
    result = response.get("result")
    op = request.get("op")
    if fault == "leak" and op == "read" and isinstance(result, dict):
        result["goal_error_m"] = [0.1]  # ground truth on the device channel
    if fault == "z_up" and op == "reset" and isinstance(result, dict):
        for t in result["layout"]["targets"]:
            x, y, z = t["position"]
            t["position"] = [x, -z, y]  # a +Z-up world
    if fault == "noisy" and op == "read" and request.get("device") == "arm" and isinstance(result, dict):
        calls += 1
        result["tcp"] = [v + 1e-7 * calls for v in result["tcp"]]  # not reproducible
    if fault == "accepts_spawn" and op == "reset" and not response["ok"] and "spawn" in response.get("error", ""):
        request["scene"].pop("spawn", None)
        request["scene"].pop("vary", None)
        real.stdin.write(json.dumps(request) + "\n")
        real.stdin.flush()
        response = json.loads(real.stdout.readline())
    if fault == "chatty_claim" and op == "claim":
        response["result"] = {"correct": False}
    sys.stdout.write(json.dumps(response) + "\n")
    sys.stdout.flush()
