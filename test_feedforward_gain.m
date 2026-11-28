%% DAB feedforward-gain test: run from the DAB_OBC/models folder
modelName = 'DAB_G2V_Feedforward_PI';
modelFile = fullfile(pwd, [modelName '.slx']);
gainBlock = [modelName '/PI_Controller/PlateauFF_Gain'];
gains = [0.40, 0.50, 0.60];
stopTime = 0.0065z;
samplePeriod = 1e-6;

assert(isfile(modelFile), 'Select the DAB_OBC/models folder in MATLAB first.');
load_system(modelFile);
assert(strcmp(strtrim(get_param(gainBlock, 'Gain')), 'PLATEAU_FF.Gain'), ...
    'Unexpected feedforward gain block configuration.');

t = (0:samplePeriod:stopTime)';
current = zeros(numel(t), numel(gains));
reference = zeros(numel(t), numel(gains));
feedforward = zeros(numel(t), numel(gains));

for k = 1:numel(gains)
    fprintf('Running feedforward gain = %.2f\n', gains(k));
    cfg = Simulink.SimulationInput(modelName);
    cfg = cfg.setBlockParameter(gainBlock, 'Gain', num2str(gains(k), '%.4f'));
    cfg = cfg.setModelParameter('StopTime', num2str(stopTime, '%.6f'), ...
        'ReturnWorkspaceOutputs', 'on');
    result = sim(cfg);

    reference(:, k) = sampleLoggedSignal(result, 'i_ref_cccv', t);
    current(:, k) = sampleLoggedSignal(result, 'i_out_scope_filtered', t);
    feedforward(:, k) = sampleLoggedSignal(result, 'plateau_ff_boost_rad', t);
end

assert(all(max(abs(reference - reference(:,1)), [], 1) < 1e-8), ...
    'Current reference differs between test runs.');
ref = reference(:, 1);
target = ref(end);
rampStart = find(ref > 0.005*target, 1, 'first');
rampEnd = find(ref >= 0.999999*target, 1, 'first');
assert(~isempty(rampStart) && ~isempty(rampEnd), 'Reference ramp not detected.');

startup = (t >= t(rampStart)) & (t <= t(rampStart) + 0.6e-3);
postRamp = t >= t(rampEnd);
finalWindow = t >= (t(end) - 2e-3);

startupExcess = zeros(numel(gains),1);
overshoot = zeros(numel(gains),1);
settlingMs = NaN(numel(gains),1);
finalRmse = zeros(numel(gains),1);

for k = 1:numel(gains)
    startupExcess(k) = max(0, max(current(startup,k) - ref(startup)));
    overshoot(k) = 100*max(0, max(current(postRamp,k) - target))/target;
    finalRmse(k) = sqrt(mean((current(finalWindow,k) - ref(finalWindow)).^2));

    post = current(postRamp,k);
    times = t(postRamp);
    lastOut = find(abs(post - target) > 0.02*target, 1, 'last');
    if isempty(lastOut)
        settlingMs(k) = 0;
    elseif lastOut < numel(times)
        settlingMs(k) = 1e3*(times(lastOut+1) - times(1));
    end
end

summary = table(gains(:), startupExcess, overshoot, settlingMs, finalRmse, ...
    'VariableNames', {'FF_Gain','Startup_Excess_A','Overshoot_pct', ...
    'Settling_ms','Final_RMSE_A'});
disp(summary);

figure('Color','w','Name','Feedforward Gain Test');
tiledlayout(2,1);
nexttile;
plot(t*1e3, ref, 'k--', 'LineWidth', 1.5, 'DisplayName', 'Current reference');
hold on;
for k = 1:numel(gains)
    plot(t*1e3, current(:,k), 'LineWidth', 1.2, 'DisplayName', sprintf('Feedforward gain %.2f', gains(k)));
end
title('Battery Current Response');
xlabel('Time (ms)'); ylabel('Battery current (A)');
legend('Location','best'); grid on;

nexttile;
for k = 1:numel(gains)
    plot(t*1e3, current(:,k) - ref, 'LineWidth', 1.2, 'DisplayName', sprintf('Feedforward gain %.2f', gains(k)));
    hold on;
end
xlim([0.5 2]);
title('Startup Current Tracking Error');
xlabel('Time (ms)'); ylabel('Current error (A)');
legend('Location','best'); grid on;

% Temporary simulation overrides: the .slx file is not modified or saved.

function values = sampleLoggedSignal(simResult, variableName, sampleTimes)
    signal = simResult.get(variableName);
    assert(isa(signal, 'timeseries'), 'Expected timeseries: %s', variableName);
    [time, indices] = unique(double(signal.Time(:)), 'last');
    data = double(signal.Data(:));
    assert(numel(data) == numel(signal.Time(:)), 'Unexpected signal shape: %s', variableName);
    assert(time(1) <= sampleTimes(1) && time(end) >= sampleTimes(end)-1e-9, ...
        'Incomplete signal: %s', variableName);
    values = interp1(time, data(indices), sampleTimes, 'linear', 'extrap');
end
