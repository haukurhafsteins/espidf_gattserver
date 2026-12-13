"""Compile the production send functions against fake host APIs, without an SDK."""
from pathlib import Path
import sys


def function(source: str, signature: str) -> str:
    start = source.index(signature)
    opening = source.index("{", start)
    depth = 1
    end = opening + 1
    while depth:
        depth += (source[end] == "{") - (source[end] == "}")
        end += 1
    return source[start:end]


def main() -> None:
    root = Path(sys.argv[1])
    destination = Path(sys.argv[2])
    esp = (root / "gatt.cpp").read_text()
    zephyr = (root / "backends/zephyr/gattserver_zephyr.cpp").read_text()
    groups = [
        ("esp", esp, ["esp_err_t gatt_notify(", "esp_err_t gatt_notify_custom(", "bool gatt_is_notify_ready("]),
        ("zephyr", zephyr, ["esp_err_t notify_payload(",
            "esp_err_t gattserver_notify(", "esp_err_t gattserver_notify_reliable(",
            "esp_err_t gattserver_notify_serialized(", "esp_err_t gattserver_notify_custom(",
            "bool gattserver_is_notify_ready("]),
    ]
    result = []
    for namespace, source, signatures in groups:
        result.append("namespace " + namespace + " {\n")
        # Absent on the pre-fix baseline so the regression can run and fail.
        helper = "static bool notification_link_ready("
        if helper in source:
            result.append(function(source, helper))
        result.extend(function(source, signature) for signature in signatures)
        result.append("}\n")
    destination.write_text("\n".join(result))


if __name__ == "__main__":
    main()
