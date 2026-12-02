"""Prepare a running local campaign dashboard without resuming or granting trials."""

import argparse
import json
import sys
import time
import urllib.error
import urllib.request


def prepare(port=8788, timeout=600):
    base = f"http://127.0.0.1:{port}"
    deadline = time.monotonic() + timeout

    def request(path, token=None):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("Preparation wait timed out; the server may still be preparing. Check the dashboard.")
        body = None if token is None else json.dumps({"csrfToken": token}).encode()
        action = urllib.request.Request(
            base + path, data=body, headers={"Content-Type": "application/json"} if body else {})
        try:
            with urllib.request.urlopen(action, timeout=min(remaining, 30)) as response:
                return json.load(response)
        except urllib.error.HTTPError as error:
            details = json.load(error)
            raise RuntimeError(f"Dashboard refused preparation: {details['error']}") from error

    current = request("/api/status")
    accounting = current["used"], current["budget"]
    if current["coordinator"]["restartRequired"]:
        raise RuntimeError("Restart the dashboard with the current implementation before preparing.")
    if current["running"] or current["rendering"]["running"]:
        raise RuntimeError("Stop the episode and rendering workers before preparing.")
    if current["migration"]["status"] != "running" and (
            current["migration"]["status"] != "ready" or current["updateAvailable"]):
        request("/api/upgrade", current["csrfToken"])
        current = request("/api/status")

    previous = None
    while True:
        migration = current["migration"]
        progress = current["version"], migration["status"], migration["stage"]
        if progress != previous:
            print(f"{progress[0]}: {progress[2]}", flush=True)
            previous = progress
        if current["running"] or (current["used"], current["budget"]) != accounting:
            raise RuntimeError("Campaign activity or trial accounting changed while preparing; inspect the dashboard.")
        if migration["status"] == "failed":
            raise RuntimeError(f"Preparation failed: {migration['error']}. See {base}/migration.log")
        if migration["status"] == "ready":
            if not current["pinnedRuntime"] or current["updateAvailable"] or current["rendering"]["running"]:
                raise RuntimeError("Preparation did not leave a current, pinned, stopped runtime.")
            print(f"Ready: {current['version']}; {current['used']}/{current['budget']} trials spent/authorized. "
                  "No episode started or trials granted.")
            return
        if migration["status"] != "running":
            raise RuntimeError("Preparation is no longer running or ready; inspect the dashboard.")
        time.sleep(min(2, max(0, deadline - time.monotonic())))
        current = request("/api/status")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8788, help="Local campaign dashboard port (default: 8788)")
    parser.add_argument("--timeout", type=int, default=600, help="Maximum wait in seconds (default: 600)")
    args = parser.parse_args(argv)
    if not 1 <= args.port <= 65535 or args.timeout <= 0:
        parser.error("Use a valid port and a positive timeout.")
    try:
        prepare(args.port, args.timeout)
    except urllib.error.URLError as error:
        print(f"ERROR: Cannot reach the dashboard: {error.reason}. "
              "Start it with sh scripts/dashboard.sh, then retry.", file=sys.stderr)
        return 1
    except (RuntimeError, ValueError, TimeoutError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
