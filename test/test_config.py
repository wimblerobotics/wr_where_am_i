# Copyright 2026 Wimble Robotics
# SPDX-License-Identifier: Apache-2.0
"""The shipped config lists every parameter, with the node's defaults and types."""

import ast
from pathlib import Path
import re

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
SOURCE = PACKAGE / 'wr_where_am_i' / 'where_am_i.py'
CONFIG = PACKAGE / 'config' / 'where_am_i.yaml'


def test_config_lists_every_parameter_with_its_default():
    declared = {name: ast.literal_eval(value)
                for name, value in re.findall(r"p\('([a-z_]+)', ([^)]*)\)", SOURCE.read_text())}
    configured = yaml.safe_load(CONFIG.read_text())['where_am_i']['ros__parameters']
    assert set(configured) == set(declared)
    for name, default in declared.items():
        assert type(configured[name]) is type(default), name
        assert configured[name] == pytest.approx(default), name
