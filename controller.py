from typing import Any

# controller.py
def CL_Control(mission: Any, e_prev: Any = 0.0, KP: float = 0.15, KD: float = 0.6):
        """
        Compute PD control action u[t] = KP*e[t] + KD*(e[t] - e_prev).

        Args:
          mission: object passed to depth_error to obtain current error e[t].
          e_prev: previous error e[t-1] (default 0.0).
          KP: proportional gain.
          KD: derivative gain.

        Returns:
          A tuple (Control_Action, e_current) where Control_Action is the computed control
          and e_current is the current error (to be stored for next call).
        """
        e_current = depth_error(mission)
        Control_Action = KP * e_current + KD * (e_current - e_prev)
        return Control_Action, e_current

def depth_error(mission: Any):
    """
    ValueError: if no suitable reference or output attribute/method is found on the mission.
    """
    def _extract(obj: Any, candidates):
        for name in candidates:
            if hasattr(obj, name):
                val = getattr(obj, name)
                return val() if callable(val) else val
        return None

    ref_names = ("reference_depth", "ref_depth", "depth_reference", "target_depth", "reference")
    out_names = ("output_depth", "current_depth", "depth_output", "depth", "output")

    ref = _extract(mission, ref_names)
    out = _extract(mission, out_names)

    if ref is None:
        raise ValueError(f"No reference depth attribute/method found on Mission. Checked: {ref_names}")
    if out is None:
        raise ValueError(f"No output depth attribute/method found on Mission. Checked: {out_names}")

    # Coerce to numeric (numpy) to ensure subtraction is supported and to satisfy type checkers.
    import numpy as np
    try:
        ref_arr = np.asarray(ref)
        out_arr = np.asarray(out)
        diff = ref_arr - out_arr
    except Exception as e:
        raise TypeError(f"Cannot subtract reference and output (types: {type(ref)}, {type(out)}): {e}")

    return diff


    