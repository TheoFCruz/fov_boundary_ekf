%GENERATERESULTS Run every gradient source on each scenario and save the runs.
%
% For each scenario, runs the gradient sources of the methodology (sec. 1.5)
% with the same settings and sensor noise over several noise seeds, and
% writes into results/ (ignored by Git). The box compares all four sources;
% the cluttered field is a validation of the EKF (iii) against the oracle:
%
%   results/runs.csv                          one row per scenario, source
%                                             and seed (metrics.runSummary,
%                                             plus time per step)
%   results/<scenario>/runs/<source>_seed<k>.mat    the complete result and
%                                             the policy margin, for plotting
%                                             without simulating again
%
% It then calls scripts/plotResults.m, which writes the tables and figures
% from these files; rerun plotResults alone to change only the output. A
% complete run (3 seeds) takes about 20 minutes and the saved runs take
% about 1 GB. scenariosToRun reruns only some scenarios; the rows of the
% others are kept from the previous results/runs.csv. Each scenario's
% settings mirror its run script (scripts/runBoxInFrontOfWall.m,
% scripts/runClutteredField.m).

run('startup.m');

% --- Scenarios to (re)run ---
scenariosToRun = ["boxInFrontOfWall", "clutteredField"];

% --- Settings shared by every run ---
rangeNoiseStd = 0.1;             % range noise (m); the filters assume the same
seeds = 1:3;                     % noise seeds
sources = ["oracle", "latest", "filter", "filter-conservative"];
latexLabels = ["(i) or\'aculo", "(ii) leitura", "(iii) EKF", "(iv) EKF, $\eta = 0$"];

% --- Settings per scenario (controller as in each run script) ---
% Sources: which of the sources above to run.
settings = struct('Name', {}, 'Factory', {}, 'Label', {}, 'StopTime', {}, ...
    'RateFactor', {}, 'DistanceMargin', {}, 'Sources', {});
settings(end + 1) = struct('Name', "boxInFrontOfWall", ...
    'Factory', @scenarios.boxInFrontOfWall, 'Label', "Caixa", ...
    'StopTime', 18, 'RateFactor', 6, 'DistanceMargin', 0.1, 'Sources', sources);
settings(end + 1) = struct('Name', "clutteredField", ...
    'Factory', @scenarios.clutteredField, 'Label', "Postes", ...
    'StopTime', 30, 'RateFactor', 6, 'DistanceMargin', 0.1, ...
    'Sources', ["oracle", "filter"]);
inputWeights = diag([1, 1, 0.25]);
params = estimation.defaultTransportParams();

outputRoot = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'results');
previousRuns = table();
if any(~ismember([settings.Name], scenariosToRun))
    previousRuns = readtable(fullfile(outputRoot, 'runs.csv'), 'TextType', 'string');
end
runs = table();
for scenarioIndex = 1:numel(settings)
    setting = settings(scenarioIndex);
    if ~ismember(setting.Name, scenariosToRun)
        runs = [runs; previousRuns(previousRuns.Scenario == setting.Label, :)]; %#ok<AGROW>
        continue
    end
    runFolder = fullfile(outputRoot, setting.Name, 'runs');
    if ~isfolder(runFolder)
        mkdir(runFolder);
    end
    distanceMargin = setting.DistanceMargin;
    policyConfig = struct( ...
        'InputWeights', inputWeights, ...
        'InputRatePenalty', setting.RateFactor * inputWeights, ...
        'DistanceMargin', distanceMargin, ...
        'GradientDirections', "axes+diagonals");

    [~, sourceIndices] = ismember(setting.Sources, sources);
    for sourceIndex = sourceIndices
        for seed = seeds
            fprintf('%s, %s, seed %d ...\n', setting.Name, sources(sourceIndex), seed);
            scenario = setting.Factory();
            scenario.Time.Stop = setting.StopTime;
            scenario.Sensor.RangeNoiseStd = rangeNoiseStd;
            scenario.Sensor.Seed = seed;
            scenario = scenarios.withGradientSource( ...
                scenario, sources(sourceIndex), params, policyConfig);
            runTimer = tic;
            result = simulation.runScenario(scenario);
            stepTime = 1000 * toc(runTimer) / numel(result.PolicyDiagnostics);

            row = struct2table(metrics.runSummary(result, distanceMargin));
            row = addvars(row, setting.Label, latexLabels(sourceIndex), ...
                sources(sourceIndex), seed, stepTime, 'Before', 1, 'NewVariableNames', ...
                {'Scenario', 'Source', 'SourceKey', 'Seed', 'StepTime'});
            runs = [runs; row]; %#ok<AGROW>
            save(fullfile(runFolder, sprintf('%s_seed%d.mat', sources(sourceIndex), seed)), ...
                'result', 'distanceMargin');
        end
    end
end
writetable(runs, fullfile(outputRoot, 'runs.csv'));

% Tables and figures from the saved runs.
run(fullfile(fileparts(mfilename('fullpath')), 'plotResults.m'));
