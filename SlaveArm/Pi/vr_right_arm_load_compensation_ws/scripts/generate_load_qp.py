"""Generate the fixed-size native QP. Runtime binaries do not import Python OSQP."""
from pathlib import Path

import numpy as np
import osqp
from scipy import sparse


root = Path(__file__).resolve().parents[1]
solver = osqp.OSQP()
solver.setup(P=sparse.eye(6, format='csc'), q=np.zeros(6),
             A=sparse.csc_matrix(np.ones((7, 6))), l=-np.ones(7), u=np.ones(7),
             verbose=False, eps_abs=1.e-5, eps_rel=1.e-5, max_iter=160,
             polishing=False, adaptive_rho=False)
solver.codegen(str(root / 'dependencies/load_qp'), parameters='matrices',
               extension_name=None, prefix='load_', force_rewrite=True)
