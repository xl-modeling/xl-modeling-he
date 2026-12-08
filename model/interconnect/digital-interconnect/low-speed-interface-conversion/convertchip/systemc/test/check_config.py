"""Offline constructor rejection tests; copies are written only in the build tree."""
import copy
import json
from pathlib import Path
import subprocess
import sys

binary, source, destination = sys.argv[1:]
base = json.loads(Path(source).read_text())
root = Path(destination)
root.mkdir(parents=True, exist_ok=True)
cases = {}
for name, field, value in [
    ("system_clock_range", "system_clock", 29999999),
    ("buffer_range", "buffer_depth", 1025),
    ("spi_half_period_range", "half_period_cycles", [8, 33, 130, 260]),
    ("negative_latency", "latency", -1),
    ("i2c_in_range_but_not_discrete", "i2c_clock", 200000),
    ("bool_type", "timing_enabled", "false"),
    ("array_type", "info_data", [0.5]),
    ("divider_shape", "half_period_cycles", [8, 33]),
    ("info_shape", "info_data", []),
]:
    item = copy.deepcopy(base)
    item[field]["value"] = value
    cases[name] = item
item = copy.deepcopy(base)
del item["publish_cycles"]
cases["missing_delayed_path_parameter"] = item
item = copy.deepcopy(base)
del item["latency"]["source"]
cases["missing_source"] = item
cases["malformed_json"] = "{"
passed = 0
for name, config in {"valid": base, **cases}.items():
    path = root / (name + ".json")
    path.write_text(config if isinstance(config, str) else json.dumps(config))
    result = subprocess.run([binary, "--validate", str(path)], capture_output=True, text=True)
    expected_success = name == "valid"
    if (result.returncode == 0) != expected_success:
        print("FAIL", name, result.stdout, result.stderr)
        sys.exit(1)
    passed += 1
report = {"passed": passed, "failed": 0, "invalid_configs_rejected": len(cases)}
(root / "summary.json").write_text(json.dumps(report, indent=2) + "\n")
print(json.dumps(report))
