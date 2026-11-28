function add_dab_analysis_logs(modelsFolder)
%ADD_DAB_ANALYSIS_LOGS Add analysis-only loggers to both G2V DAB models.
%
% Usage (from the Models folder):
%   add_dab_analysis_logs
%
% Or provide an explicit Models folder:
%   add_dab_analysis_logs('C:\path\to\DAB_OBC\Models')
%
% Existing signals in BOTH models (left unchanged):
%   i_ref_cccv  - current reference
%   i_out       - raw battery/output current
%   phi         - final SPS phase command
%
% New To Workspace signals (Timeseries):
%   i_out_scope_filtered  - Smooth_i_out output; measurement only
%   current_pi_phase_rad  - Current_PI output, BEFORE feedforward addition
%
% Only adds logging sinks/branches. Does not change control or plant paths.
% Creates an unmodified original backup in ../Archive/Before_Analysis_Logging.
% Safe to rerun: it will not duplicate existing logging blocks.

    if nargin < 1 || isempty(modelsFolder)
        modelsFolder = pwd;
    end
    modelsFolder = char(modelsFolder);
    assert(isfolder(modelsFolder), 'Models folder does not exist: %s', modelsFolder);

    models = {'DAB_G2V_Conventional_PI', 'DAB_G2V_Feedforward_PI'};
    archiveFolder = fullfile(modelsFolder, '..', 'Archive', 'Before_Analysis_Logging');
    if ~isfolder(archiveFolder)
        mkdir(archiveFolder);
    end

    previousDir = pwd;
    restoreDir = onCleanup(@() cd(previousDir)); %#ok<NASGU>
    cd(modelsFolder); % Allows any relative model-init dependencies to resolve.

    % Confirm both source files exist before touching either.
    for k = 1:numel(models)
        assert(isfile([models{k} '.slx']), 'Missing model: %s.slx', models{k});
        assert(~bdIsLoaded(models{k}), ...
            'Close model %s in MATLAB before running this script.', models{k});
    end

    for k = 1:numel(models)
        model = models{k};
        sourceFile = fullfile(modelsFolder, [model '.slx']);
        backupFile = fullfile(archiveFolder, [model '.slx']);

        if ~isfile(backupFile)
            [ok, message] = copyfile(sourceFile, backupFile);
            assert(ok, 'Could not back up %s: %s', model, message);
        end

        load_system(sourceFile);
        try
            % These are already logged in the supplied models.
            require_logger([model '/PI_Controller/Log_Iref_CCCV'], 'i_ref_cccv');
            require_logger([model '/Measurements/Log_i_out'], 'i_out');
            require_logger([model '/Measurements/Log_phi'], 'phi');

            n1 = ensure_logger( ...
                [model '/Measurements'], 'Smooth_i_out', ...
                'Log_i_out_filtered', 'i_out_scope_filtered', [800 1040 995 1070]);

            n2 = ensure_logger( ...
                [model '/PI_Controller'], 'Current_PI', ...
                'Log_current_pi_phase', 'current_pi_phase_rad', [815 -110 1010 -80]);

            if n1 || n2
                save_system(model); % Keeps exact same .slx filename.
                fprintf('[UPDATED] %s.slx: filtered current and PI-phase loggers available.\n', model);
            else
                fprintf('[UNCHANGED] %s.slx: required loggers already exist.\n', model);
            end
            close_system(model, 0);
        catch ME
            close_system(model, 0);
            rethrow(ME);
        end
    end
    fprintf('Both models have i_ref_cccv (existing), i_out_scope_filtered and current_pi_phase_rad.\n');
end

function require_logger(path, variableName)
% Confirm existing logging is present; do not change it.
    assert(getSimulinkBlockHandle(path) ~= -1, 'Missing required logger: %s', path);
    assert(strcmp(get_param(path, 'BlockType'), 'ToWorkspace'), ...
        'Not a To Workspace block: %s', path);
    actualName = get_param(path, 'VariableName');
    assert(strcmp(actualName, variableName), ...
        'Unexpected variable at %s: %s (expected %s)', path, actualName, variableName);
end

function created = ensure_logger(subsystem, sourceName, blockName, variableName, position)
% Add an analysis logger to the source block's output, branching its signal.
    source = [subsystem '/' sourceName];
    sink = [subsystem '/' blockName];
    assert(getSimulinkBlockHandle(source) ~= -1, 'Missing source block: %s', source);
    sourcePorts = get_param(source, 'PortHandles');
    assert(~isempty(sourcePorts.Outport), 'Source has no output port: %s', source);

    if getSimulinkBlockHandle(sink) ~= -1
        require_logger(sink, variableName);
        sinkPorts = get_param(sink, 'PortHandles');
        lineHandle = get_param(sinkPorts.Inport(1), 'Line');
        assert(lineHandle ~= -1, 'Logger exists but is not connected: %s', sink);
        assert(get_param(lineHandle, 'SrcPortHandle') == sourcePorts.Outport(1), ...
            'Logger exists but receives the wrong signal: %s', sink);
        created = false;
        return;
    end

    add_block('simulink/Sinks/To Workspace', sink, ...
        'VariableName', variableName, ...
        'SaveFormat', 'Timeseries', ...
        'SampleTime', '-1', ...
        'MaxDataPoints', 'inf', ...
        'Position', position);
    sinkPorts = get_param(sink, 'PortHandles');
    add_line(subsystem, sourcePorts.Outport(1), sinkPorts.Inport(1), 'autorouting', 'on');
    created = true;
end
