from __future__ import annotations


def test_register_clm_exposes_model() -> None:
    import andes.models

    from andes_clm import register_clm

    register_clm()

    assert ("clm", ["CLM"]) in andes.models.file_classes
