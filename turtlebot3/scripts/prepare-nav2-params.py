"""Set the same action acknowledgment timeout for the Nav2 reference run."""

from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
import yaml


source = Path(get_package_share_directory("nav2_bringup")) / "params/nav2_params.yaml"
params = yaml.safe_load(source.read_text())
params["bt_navigator"]["ros__parameters"]["default_server_timeout"] = 500
Path(sys.argv[1]).write_text(yaml.safe_dump(params, sort_keys=False))
