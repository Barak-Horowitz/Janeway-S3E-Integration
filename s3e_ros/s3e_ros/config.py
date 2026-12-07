"""Reading node parameters from the YAML config (``config/sim.yaml``).

The nodes are created with ``automatically_declare_parameters_from_overrides``,
so every parameter in the node's YAML section is declared; there are no
defaults in code.  A missing required parameter is an error that names it.
"""

from rclpy.node import Node


def required(node: Node, name: str):
    """The value of a parameter that must be in the config."""
    if not node.has_parameter(name):
        raise RuntimeError(
            f"{node.get_name()}: parameter '{name}' is missing from the config file "
            f"(see s3e_ros/config/sim.yaml)"
        )
    return node.get_parameter(name).value


def optional_map(node: Node, prefix: str) -> dict:
    """A YAML map under ``prefix`` as ``{key: value}``; empty if absent.

    E.g. ``mu_overrides: {robot1.holding: 2.0}`` gives ``{"robot1.holding": 2.0}``.
    """
    return {key: parameter.value
            for key, parameter in node.get_parameters_by_prefix(prefix).items()}
