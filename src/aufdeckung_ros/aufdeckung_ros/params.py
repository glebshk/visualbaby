"""Parameter overrides typed from text, for launch arguments such as l2_lio_sim's lio_set."""

from __future__ import annotations

import re


def parse_param_overrides(text: str) -> dict[str, bool | int | float | str]:
    """"mapping.gyr_cov_input=0.0001,init_map_size=10" -> {name: value}.

    ROS 2 refuses a value of another type than the parameter's, so the type follows the text:
    true/false -> bool, digits only -> int, anything else float() takes -> float (write 1.0, not 1,
    for a float parameter), otherwise a string.
    """
    out: dict[str, bool | int | float | str] = {}
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        name, sep, value = item.partition("=")
        name, value = name.strip(), value.strip()
        if not sep or not name:
            raise ValueError(f"expected name=value, got {item!r}")
        if value.lower() in ("true", "false"):
            out[name] = value.lower() == "true"
        elif re.fullmatch(r"[+-]?\d+", value):
            out[name] = int(value)
        else:
            try:
                out[name] = float(value)
            except ValueError:
                out[name] = value
    return out
