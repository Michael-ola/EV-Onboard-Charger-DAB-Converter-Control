%% Quick feedforward slew-rate test (one 7 ms simulation)
% Run from DAB_OBC/models. The original .slx is never edited.

modelDir = pwd;
sourceModel = 'DAB_G2V_Feedforward_PI';
sourceFile = fullfile(modelDir, [sourceModel '.slx']);
assert(isfile(sourceFile), 'Open DAB_OBC/models as the MATLAB Current Folder.');

riseRate = 150;            % rad/s; one exploratory setting
fallRate = -150;           % rad/s
stopTime = 0.007;          % 7 ms: enough to inspect startup and first settling
samplePeriod = 1e-6;      % 1 us for compact plots and metrics

% Experiment runs on a temporary .slx copy.
workDir = tempname;
mkdir(workDir);
testModel = 'DAB_G2V_FF_SlewTest';
testFile = fullfile(workDir, [testModel '.slx']);
copyfile(sourceFile, testFile);
cleanup = onCleanup(@() closeTemporaryModel(testModel, workDir));
load_system(testFile);

controller = [testModel '/PI_Controller'];
gainBlock = [controller '/PlateauFF_Gain'];
addBlock = [controller '/PlateauFF_AddToPI'];
logger = [controller '/PlateauFF_LogBoost'];
limiter = [controller '/FF_RateLimiter'];
originalLogger = [controller '/Log_FF_Original'];

% Replace only the feedforward signal connection in the temporary copy.
gainPorts = get_param(gainBlock, 'PortHandles');
feedforwardLine = get_param(gainPorts.Outport(1), 'Line');
assert(feedforwardLine ~= -1, 'Feedforward connection was not found.');
delete_line(feedforwardLine);

add_block('simulink/Discontinuities/Rate Limiter', limiter, ...
    'Position', [965, 315, 1020, 350], ...
    'RisingSlewLimit', num2str(riseRate), ...
    'FallingSlewLimit', num2str(fallRate), ...
    'SampleTimeMode', 'continuous');
add_line(controller, 'PlateauFF_Gain/1', 'FF_RateLimiter/1', 'autorouting', 'on');
add_line(controller, 'FF_RateLimiter/1', 'PlateauFF_AddToPI/2', 'autorouting', 'on');
add_line(controller, 'FF_RateLimiter/1', 'PlateauFF_LogBoost/1', 'autorouting', 'on');

add_block('simulink/Sinks/To Workspace', originalLogger, ...
    'Position', [1060, 425, 1210, 450], ...
    'VariableName', 'ff_unlimited', 'SaveFormat', 'Timeseries');
add_line(controller, 'PlateauFF_Gain/1', 'Log_FF_Original/1', 'autorouting', 'on');

fprintf('Running one %.1f ms simulation, feedforward slew +/- %.0f rad/s...\n', ...
    stopTime*1e3, riseRate);
settings = Simulink.SimulationInput(testModel);
settings = settings.setModelParameter('StopTime', num2str(stopTime), ...
    'ReturnWorkspaceOutputs', 'on');
result = sim(settings);

t = (0:samplePeriod:stopTime)';
ref = readSignal(result, 'i_ref_cccv', t);
current = readSignal(result, 'i_out_scope_filtered', t);
ffBefore = readSignal(result, 'ff_unlimited', t);
ffAfter = readSignal(result, 'plateau_ff_boost_rad', t);
target = ref(end);

startIndex = find(ref > 0.005*target, 1, 'first');
endIndex = find(ref >= 0.999999*target, 1, 'first');
assert(~isempty(startIndex) && ~isempty(endIndex), 'Reference timing not found.');

startupMask = (t >= t(startIndex)) & (t <= t(startIndex) + 0.6e-3);
postRampMask = t >= t(endIndex);
startupExcess = max(0, max(current(startupMask) - ref(startupMask)));
overshoot = 100 * max(0, max(current(postRampMask) - target)) / target;
post = current(postRampMask);
postTimes = t(postRampMask);
lastOut = find(abs(post-target) > 0.02*target, 1, 'last');
settlingMs = NaN;
if isempty(lastOut)
    settlingMs = 0;
elseif lastOut < numel(postTimes)
    settlingMs = 1e3 * (postTimes(lastOut+1) - postTimes(1));
end

fprintf('\nONE-RUN RESULTS (7 ms)\n');
fprintf('Startup current excess: %.4f A (previous gain 1.00: 1.0828 A)\n', startupExcess);
fprintf('Current overshoot:      %.4f %% (previous gain 1.00: 0.1258 %%)\n', overshoot);
fprintf('Settling after command: %.4f ms (previous gain 1.00: 1.589 ms)\n', settlingMs);
fprintf('Max feedforward (old):  %.4f rad\n', max(ffBefore));
fprintf('Max feedforward (new):  %.4f rad\n', max(ffAfter));

figure('Color','w','Name','Feedforward Slew-Rate Test');
tiledlayout(2,1);
nexttile;
plot(t*1e3, ffBefore, '--', 'LineWidth', 1.3, 'DisplayName', 'Original feedforward'); hold on;
plot(t*1e3, ffAfter, 'LineWidth', 1.5, 'DisplayName', 'Slew-limited feedforward');
xlim([0 4]); ylabel('Phase shift (rad)'); title('Feedforward Phase-Shift Command');
legend('Location','best'); grid on;

nexttile;
plot(t*1e3, ref, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Current reference'); hold on;
plot(t*1e3, current, 'LineWidth', 1.4, 'DisplayName', 'Battery current');
xlim([0 7]); xlabel('Time (ms)'); ylabel('Current (A)');
title('Battery Current Response'); legend('Location','best'); grid on;

% The temporary model is closed and deleted automatically when this script ends.
clear cleanup;

function values = readSignal(simResult, variableName, times)
    signal = simResult.get(variableName);
    assert(isa(signal, 'timeseries'), 'Expected timeseries: %s', variableName);
    [t, ix] = unique(double(signal.Time(:)), 'last');
    data = double(signal.Data(:));
    values = interp1(t, data(ix), times, 'linear', 'extrap');
end

function closeTemporaryModel(modelName, folder)
    if bdIsLoaded(modelName)
        close_system(modelName, 0);
    end
    if isfolder(folder)
        try
            rmdir(folder, 's');
        catch
            warning('Temporary experiment folder not deleted: %s', folder);
        end
    end
end
