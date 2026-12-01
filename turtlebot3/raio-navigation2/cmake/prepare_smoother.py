"""Use the pinned Nav2 command callbacks and timer via native data bindings."""

from pathlib import Path
import sys

source, target = map(Path, sys.argv[1:])
text = source.read_text()
start = "\nvoid VelocitySmoother::inputCommandStampedCallback("
end = "\nrcl_interfaces::msg::SetParametersResult\nVelocitySmoother::dynamicParametersCallback("
if text.count(start) != 1 or text.count(end) != 1:
    raise ValueError("Unexpected upstream velocity smoother source boundaries")
result = text[:text.index("#include")] + text[text.index(start):text.index(end)]
target.write_text(result)
