function run_spar_sweep(fracs)
% RUN_SPAR_SWEEP  Best design for several rear spar positions, from the same search.
% The search (run_search) records where every fixed point sits but does not apply the rear spar rule,
% so this needs no new search: it runs run_refine once per spar position.
%   run_spar_sweep                     positions 0.60, 0.62, 0.65, 0.68 of chord
%   run_spar_sweep([0.60 0.65])        your own positions
% Each position gets its own results\run_### folder (top_designs.csv). A summary, spar_sweep.csv, goes
% in the last of them. About 8 minutes per position.
if nargin < 1, fracs = [0.60 0.62 0.65 0.68]; end
p = mw_params();
out = nan(numel(fracs), 9);  dirs = cell(1, numel(fracs));
for i = 1:numel(fracs)
    o = mw_opt_settings();  o.use_spar_rule = true;  o.spar_frac = fracs(i);
    fprintf('\n===== Rear spar at %.0f%% chord =====\n', 100*fracs(i));
    try
        run_refine(o);
        rd = mw_find_result('top_designs.csv');  dirs{i} = rd;
        [R, rn] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
        c = @(nm) R(1, strcmp(rn, nm));
        out(i, :) = [fracs(i), c('score'), c('peakFact_N')/1000, c('peakPin_N')/1000, c('stroke_mm'), ...
            c('front_chord'), c('railAngle_deg'), c('peakLock_N')/1000, size(R, 1)];
    catch e
        fprintf('No design found for this spar position: %s\n', e.message);
        out(i, 1) = fracs(i);  out(i, end) = 0;
    end
end
fprintf('\nRear spar sweep: best design at each position\n');
fprintf('%8s %7s %9s %9s %9s %9s %9s %9s %7s\n', 'Spar', 'Score', 'Screw kN', 'Pin kN', 'Stroke', 'Front', 'AB lean', 'Lock kN', 'Found');
for i = 1:numel(fracs)
    fprintf('%7.0f%% %7.3f %9.1f %9.1f %9.1f %8.1f%% %9.1f %9.1f %7d\n', 100*out(i,1), out(i,2), out(i,3), out(i,4), out(i,5), 100*out(i,6), out(i,7), out(i,8), out(i,9));
end
last = dirs(~cellfun(@isempty, dirs));
if ~isempty(last)
    fid = fopen(fullfile(last{end}, 'spar_sweep.csv'), 'w');
    fprintf(fid, 'spar_frac,score,screw_kN,pin_kN,stroke_mm,front_chord,rail_angle_deg,lock_kN,designs_found,run_folder\n');
    for i = 1:numel(fracs)
        if isempty(dirs{i}), rn_ = ''; else, [~, rn_] = fileparts(dirs{i}); end
        fprintf(fid, '%.3f,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%.4g,%d,%s\n', out(i, 1:8), out(i, 9), rn_);
    end
    fclose(fid);
    fprintf('Saved spar_sweep.csv in %s\n', last{end});
end
end
