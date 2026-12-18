import importlib.util, json, sys, copy, os
HERE = os.path.dirname(os.path.abspath(__file__))
# full-size Fusion script in phase7, found relative to this folder (was a hardcoded Linux path)
B31 = os.path.normpath(os.path.join(HERE, '..', '..', 'phase7', 'fusion', 'BuildFlap', 'BuildFlap.py'))
S = 5.5
spec = importlib.util.spec_from_file_location('b31', B31)
b31 = importlib.util.module_from_spec(spec); spec.loader.exec_module(b31)
def full_model(degs):
    P, up, lo, K = b31.load_inputs()
    P = copy.deepcopy(P)
    P['wing']['span_ratio'] = 210.0 * S / 3800.0
    P['belt']['t_carbon'] = 1.0 * S      # TPU 1.0 mm in the model
    P['belt']['t_rubber'] = 0.5 * S      # rubber sheet 0.5 mm
    P['fixed_wing']['t_skin'] = 1.2 * S  # printed PLA cover 1.2 mm
    P['anchor_lap']['lap_len'] = 10 * S
    P['anchor_lap']['joggle_ramp'] = 2 * S
    P['tip_joint']['overlap'] = 8 * S
    P['flap_deg'] = list(degs)
    M = b31.compute_model(P, up, lo, K)
    return P, up, lo, K, M
