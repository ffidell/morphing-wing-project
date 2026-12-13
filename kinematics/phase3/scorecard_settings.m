function c = scorecard_settings()
% SCORECARD_SETTINGS  Starting weights and scoring of the design scorecard (run_scorecard).
% The interactive page (design_scorecard.html) starts from these weights; there you can move them freely.
% The PDF and CSV use these values. Kept out of mw_params / mw_opt_settings on purpose, so changing a weight
% here does not start a new run folder.

%% ---- Category weights (any positive numbers; only their ratios matter) --------------------
c.weights = struct( ...
    'Loads',       1, ...   % screw, pin and lock forces, side load on the screw guide
    'Robustness',  1, ...   % spare fitting room, worst transmission angle
    'Kinematics',  1, ...   % screw stroke, even flap rate, margin to the dead point
    'Size',        1, ...   % link mass, largest lug, largest pin
    'Precision',   1, ...   % free play, deflection under load, tail-path difference
    'Skin',        1, ...   % bottom-skin slack margin, top-skin stretch
    'Tolerance',   1);      % flap-angle error for +-1 mm build error on every length

%% ---- Scoring ---------------------------------------------------------------------------------
c.scale = 0.30;     % a design this much worse than the best one on a measure scores 0 on it (0.30 = 30 %);
                    % the best scores 1. Small differences therefore stay small.
c.longer_stroke_better = true;   % 2 Dec 2026: a longer screw stroke scores better (lower forces); false = shorter
                                 % is better (compact screw), as the scorecards before 2 Dec
c.tol_mm = 1.0;     % build error used in the tolerance check [mm], on each length and pivot position
end
