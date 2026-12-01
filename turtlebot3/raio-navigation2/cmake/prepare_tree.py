"""Build stock Nav2 tree control nodes with static registration."""
from pathlib import Path
import sys

source, destination = map(Path, sys.argv[1:])
destination.mkdir(parents=True, exist_ok=True)
components = (
    "control/pipeline_sequence",
    "control/recovery_node",
    "control/round_robin_node",
    "decorator/rate_controller",
)
for component in components:
    text = (source / "plugins" / f"{component}.cpp").read_text()
    # These four plugins are linked into the same library.
    text = text.replace("BT_REGISTER_NODES(factory)", f"void register_{Path(component).name}(BT::BehaviorTreeFactory & factory)")
    (destination / f"{Path(component).name}.cpp").write_text(text)
