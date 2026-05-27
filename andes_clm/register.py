"""Runtime registration helper for the local CLM prototype.

ANDES 1.9.x discovers models from ``andes.models.file_classes`` and imports
``andes.models.<module>``.  This helper exposes the workspace model under that
module path without editing the installed package.
"""

from __future__ import annotations

import sys

import andes.models

from . import clm as _clm_module


def register_clm() -> None:
    """Register ``CLM`` for subsequently created ANDES ``System`` objects."""

    module_name = "andes.models.clm"
    sys.modules[module_name] = _clm_module

    entry = ("clm", ["CLM"])
    if entry not in andes.models.file_classes:
        insert_at = 0
        for i, (fname, _classes) in enumerate(andes.models.file_classes):
            if fname == "dynload":
                insert_at = i + 1
        andes.models.file_classes.insert(insert_at, entry)

