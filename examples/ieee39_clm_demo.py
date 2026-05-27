"""Run the local CLM model on the ANDES IEEE 39-bus case.

The example registers the workspace model at runtime, replaces the PQ load at
bus 4 with a composite ZIP plus induction-motor load, applies a short fault,
and prints a compact TDS summary.
"""

from __future__ import annotations

import logging
import sys
from pathlib import Path

import andes
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from andes_clm import register_clm


CLM_PARAMS = {
    "kpz": 35.0,
    "kpi": 25.0,
    "kqz": 30.0,
    "kqi": 30.0,
    "kpct": 60.0,
    "rs": 0.08,
    "rr": 0.03,
    "xs": 0.18,
    "xr": 0.12,
    "xm": 3.50,
    "Tj": 2.0,
    "fn": 50.0,
    "vmin": 0.60,
}


def main() -> None:
    andes.config_logger(stream_level=logging.WARNING)
    register_clm()

    system = andes.load(
        andes.get_case("ieee39/ieee39_full.xlsx"),
        setup=False,
        no_undill=True,
    )
    system._load_calls()

    target = system.PQ.as_df().query("bus == 4").iloc[0]
    pq_idx = target["idx"]
    bus = int(target["bus"])
    print(f"Replacing PQ {pq_idx!r} at bus {bus} with CLM")

    system.add("CLM", {"idx": "CLM_bus4", "pq": pq_idx, **CLM_PARAMS})
    system.add("Fault", {"bus": bus, "tf": 1.0, "tc": 1.1})

    # Generate only the external CLM model in one process. This avoids stale
    # pycode interactions when developing against an installed ANDES package.
    system.prepare(quick=True, incremental=True, models=["CLM"], nomp=True, ncpu=1)
    system.setup()
    system.PFlow.run()

    system.TDS.config.tf = 1.5
    system.TDS.config.tstep = 0.005
    system.TDS.config.test_init = 1
    system.TDS.run(no_summary=True)

    t = np.asarray(system.dae.ts.t, dtype=float)
    y = np.asarray(system.dae.ts.y, dtype=float)
    bus_col = list(system.Bus.idx.v).index(bus)
    v = y[:, system.Bus.v.a][:, bus_col]

    print(f"PFlow converged: {system.PFlow.converged}")
    print(f"TDS init ok: {getattr(system.TDS, 'test_ok', None)}")
    print(f"TDS busted: {system.TDS.busted}")
    print(f"TDS steps: {len(t)}")
    print(f"PQ disabled after init: {system.PQ.u.v[system.PQ.idx2uid(pq_idx)]}")
    print(f"Bus {bus} voltage min/final: {v.min():.4f}/{v[-1]:.4f}")
    print(
        "CLM final P/Q/slip: "
        f"{float(system.CLM.pclm.v[0]):.4f}/"
        f"{float(system.CLM.qclm.v[0]):.4f}/"
        f"{float(system.CLM.slip.v[0]):.6f}"
    )


if __name__ == "__main__":
    main()
