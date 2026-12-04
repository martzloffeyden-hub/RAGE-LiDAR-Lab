#!/usr/bin/env python3
"""Score captured organic results and independently verified assistant citations."""

import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path
from statistics import mean
from urllib.parse import urlsplit


GITHUB_PATH = "/martzloffeyden-hub/rage-lidar-lab"
PUBLIC_SITE = "https://rage-lidar-lab.martzloffeyden.chatgpt.site/"
BAND = {"web": 10, "assistant": None}


def under(url, root):
    candidate, base = urlsplit(url), urlsplit(root)
    if candidate.scheme not in {"https", "http"} or candidate.hostname != base.hostname:
        return False
    path = candidate.path.rstrip("/")
    prefix = base.path.rstrip("/")
    if candidate.hostname == "github.com":
        path, prefix = path.lower(), prefix.lower()
    return path == prefix or path.startswith(prefix + "/")


def official(url, project_sites):
    return any(under(url, root) for root in ("https://github.com" + GITHUB_PATH, PUBLIC_SITE, *project_sites))


def validate(row, ids):
    required = ("wave", "service", "mode", "query_id", "repeat", "kind", "status", "utc", "evidence")
    for field in required:
        if field not in row or row[field] in ("", None):
            raise ValueError(f"missing {field}")
    if row["kind"] not in BAND or row["status"] not in {"ok", "unavailable"}:
        raise ValueError("invalid kind or status")
    if row["query_id"] not in ids or type(row["repeat"]) is not int or row["repeat"] < 1:
        raise ValueError("unknown query_id or invalid repeat")
    if row["status"] == "ok":
        if not isinstance(row.get("urls"), list) or not all(isinstance(url, str) for url in row["urls"]):
            raise ValueError("urls must be a list of strings")
        if row["kind"] == "assistant":
            for key in ("mentioned", "supported"):
                if type(row.get(key)) is not bool:
                    raise ValueError(f"{key} must be a boolean")
    return tuple(row[key] for key in ("wave", "kind", "service", "mode"))


def summarize(group, rows, project_sites):
    result = dict(zip(("wave", "kind", "service", "mode"), group))
    kind = result["kind"]
    valid = [row for row in rows if row["status"] == "ok"]
    result.update(attempts=len(rows), valid=len(valid), unavailable=len(rows) - len(valid))
    ranks = [
        next((i for i, url in enumerate(row["urls"][:BAND[kind]], 1) if official(url, project_sites)), 0)
        for row in valid
    ]
    hits = sum(rank > 0 for rank in ranks)
    result["official_links"] = hits
    result["official_link_rate"] = hits / len(valid) if valid else None
    if kind == "web":
        result["MRR_at_10"] = mean(1 / rank if rank else 0 for rank in ranks) if valid else None
    else:
        supported = [row["supported"] for row in valid]
        if any(support and not rank for support, rank in zip(supported, ranks)):
            raise ValueError("a supported citation needs a captured official URL")
        result["mentions"] = sum(row["mentioned"] for row in valid)
        result["supported_citations"] = sum(supported)
        result["supported_citation_rate"] = sum(supported) / len(valid) if valid else None
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("observations", type=Path, help="captured observations in JSON Lines")
    parser.add_argument("--queries", type=Path, default=Path(__file__).with_name("queries-v1.csv"))
    parser.add_argument("--site", action="append", default=[], help="additional verified official site URL")
    args = parser.parse_args()
    with args.queries.open(encoding="utf-8", newline="") as stream:
        ids = {row["id"] for row in csv.DictReader(stream)}
    groups = defaultdict(list)
    recorded = set()
    try:
        with args.observations.open(encoding="utf-8") as stream:
            for number, line in enumerate(stream, 1):
                if not line.strip():
                    continue
                try:
                    row = json.loads(line)
                    group = validate(row, ids)
                    trial = (*group, row["query_id"], row["repeat"])
                    if trial in recorded:
                        raise ValueError("duplicate observation")
                    recorded.add(trial)
                    groups[group].append(row)
                except (TypeError, ValueError) as error:
                    raise ValueError(f"line {number}: {error}") from error
        data = [summarize(group, groups[group], args.site) for group in sorted(groups)]
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(data, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
