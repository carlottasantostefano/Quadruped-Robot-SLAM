clc
close all
clear

disp('CALIBRAZIONE MODELLO DI MOTO')


MODEL_NAME = 'simulazione_FIN';


scanAnglesDeg = linspace(-90, 90, 21);  
NUM_RAYS = numel(scanAnglesDeg);

IDX_RANGES_START = 1;
IDX_RANGES_END   = NUM_RAYS;
IDX_X_ROBOT      = NUM_RAYS + 1;  
IDX_Y_ROBOT      = NUM_RAYS + 2;  
IDX_PSI          = NUM_RAYS + 3;   
IDX_PACKET_READY = NUM_RAYS + 4;  

EXPECTED_PACKET_COLS = NUM_RAYS + 4;


Ts = 0.1;
TCHUNK = 2.5;

NREP_F = 12;
NREP_L = 12;
NREP_R = 12;
NREP_S = 5;

x0   = 0.6;
y0   = 0.8;
psi0 = 0.0;


assignin('base', 'x0', x0);
assignin('base', 'y0', y0);
assignin('base', 'psi0', psi0);
assignin('base', 'Ts', Ts);

assignin('base', 'cmd_F', 0);
assignin('base', 'cmd_L', 0);
assignin('base', 'cmd_R', 0);
assignin('base', 'cmd_S', 1);


load_system(MODEL_NAME);


fprintf('\n--- CALIBRAZIONE AVANTI ---\n');
dataF = runCalibrationTrials(MODEL_NAME, [1 0 0 0], NREP_F, x0, y0, psi0, Ts, TCHUNK);

fprintf('\n--- CALIBRAZIONE SINISTRA ---\n');
dataL = runCalibrationTrials(MODEL_NAME, [0 1 0 0], NREP_L, x0, y0, psi0, Ts, TCHUNK);

fprintf('\n--- CALIBRAZIONE DESTRA ---\n');
dataR = runCalibrationTrials(MODEL_NAME, [0 0 1 0], NREP_R, x0, y0, psi0, Ts, TCHUNK);

fprintf('\n--- CALIBRAZIONE STOP ---\n');
dataS = runCalibrationTrials(MODEL_NAME, [0 0 0 1], NREP_S, x0, y0, psi0, Ts, TCHUNK);


results = struct();

%avanti
fwd_dx_body = zeros(size(dataF,1),1);
fwd_dy_body = zeros(size(dataF,1),1);
fwd_dth     = zeros(size(dataF,1),1);

for k = 1:size(dataF,1)
    dxw = dataF(k,1);
    dyw = dataF(k,2);
    dth = dataF(k,3);

    [dxb, dyb] = worldDeltaToBody(dxw, dyw, psi0);

    fwd_dx_body(k) = dxb;
    fwd_dy_body(k) = dyb;
    fwd_dth(k)     = dth;
end

results.FWD_SPEED_MPS       = mean(fwd_dx_body) / TCHUNK;
results.FWD_LAT_SPEED_MPS   = mean(fwd_dy_body) / TCHUNK;
results.FWD_YAW_RATE_RADPS  = mean(fwd_dth)     / TCHUNK;

%sinistra
left_dx_body = zeros(size(dataL,1),1);
left_dy_body = zeros(size(dataL,1),1);
left_dth     = zeros(size(dataL,1),1);

for k = 1:size(dataL,1)
    dxw = dataL(k,1);
    dyw = dataL(k,2);
    dth = dataL(k,3);

    [dxb, dyb] = worldDeltaToBody(dxw, dyw, psi0);

    left_dx_body(k) = dxb;
    left_dy_body(k) = dyb;
    left_dth(k)     = dth;
end

results.LEFT_DX_BIAS_MPS     = mean(left_dx_body) / TCHUNK;
results.LEFT_DY_BIAS_MPS     = mean(left_dy_body) / TCHUNK;
results.TURN_RATE_LEFT_RADPS = mean(left_dth)     / TCHUNK;

%destra
right_dx_body = zeros(size(dataR,1),1);
right_dy_body = zeros(size(dataR,1),1);
right_dth     = zeros(size(dataR,1),1);

for k = 1:size(dataR,1)
    dxw = dataR(k,1);
    dyw = dataR(k,2);
    dth = dataR(k,3);

    [dxb, dyb] = worldDeltaToBody(dxw, dyw, psi0);

    right_dx_body(k) = dxb;
    right_dy_body(k) = dyb;
    right_dth(k)     = dth;
end

results.RIGHT_DX_BIAS_MPS      = mean(right_dx_body) / TCHUNK;
results.RIGHT_DY_BIAS_MPS      = mean(right_dy_body) / TCHUNK;
results.TURN_RATE_RIGHT_RADPS  = mean(right_dth)     / TCHUNK;

%stop
stop_dx_body = zeros(size(dataS,1),1);
stop_dy_body = zeros(size(dataS,1),1);
stop_dth     = zeros(size(dataS,1),1);

for k = 1:size(dataS,1)
    dxw = dataS(k,1);
    dyw = dataS(k,2);
    dth = dataS(k,3);

    [dxb, dyb] = worldDeltaToBody(dxw, dyw, psi0);

    stop_dx_body(k) = dxb;
    stop_dy_body(k) = dyb;
    stop_dth(k)     = dth;
end

results.STOP_DX_BIAS_MPS = mean(stop_dx_body) / TCHUNK;
results.STOP_DY_BIAS_MPS = mean(stop_dy_body) / TCHUNK;
results.STOP_YAW_RATE_RADPS = mean(stop_dth) / TCHUNK;


fprintf('RISULTATI CALIBRAZIONE\n');
fprintf('FWD_SPEED_MPS       = %.6f\n', results.FWD_SPEED_MPS);
fprintf('FWD_LAT_SPEED_MPS   = %.6f\n', results.FWD_LAT_SPEED_MPS);
fprintf('FWD_YAW_RATE_RADPS  = %.6f\n', results.FWD_YAW_RATE_RADPS);

fprintf('LEFT_DX_BIAS_MPS    = %.6f\n', results.LEFT_DX_BIAS_MPS);
fprintf('LEFT_DY_BIAS_MPS    = %.6f\n', results.LEFT_DY_BIAS_MPS);
fprintf('TURN_RATE_LEFT_RADPS= %.6f\n', results.TURN_RATE_LEFT_RADPS);

fprintf('RIGHT_DX_BIAS_MPS   = %.6f\n', results.RIGHT_DX_BIAS_MPS);
fprintf('RIGHT_DY_BIAS_MPS   = %.6f\n', results.RIGHT_DY_BIAS_MPS);
fprintf('TURN_RATE_RIGHT_RADPS= %.6f\n', results.TURN_RATE_RIGHT_RADPS);

fprintf('STOP_DX_BIAS_MPS    = %.6f\n', results.STOP_DX_BIAS_MPS);
fprintf('STOP_DY_BIAS_MPS    = %.6f\n', results.STOP_DY_BIAS_MPS);
fprintf('STOP_YAW_RATE_RADPS = %.6f\n', results.STOP_YAW_RATE_RADPS);


save('motion_calibration.mat', 'results', 'dataF', 'dataL', 'dataR', 'dataS', ...
     'TCHUNK', 'Ts', 'scanAnglesDeg');

disp('File salvato: motion_calibration.mat');


figure('Name','Calibrazione modello di moto','Color','w');

subplot(3,1,1)
plot(rad2deg(dataF(:,3)),'o-','LineWidth',1.2)
grid on
title('Forward: delta theta per trial')
ylabel('deg')

subplot(3,1,2)
plot(rad2deg(dataL(:,3)),'o-','LineWidth',1.2)
hold on
plot(rad2deg(dataR(:,3)),'o-','LineWidth',1.2)
grid on
title('Turn: delta theta per trial')
legend('Left','Right')
ylabel('deg')

subplot(3,1,3)
plot(dataF(:,1),'o-','LineWidth',1.2)
hold on
plot(dataF(:,2),'o-','LineWidth',1.2)
grid on
title('Forward: delta x/y world per trial')
legend('dx world','dy world')
ylabel('m')
xlabel('trial')



function data = runCalibrationTrials(MODEL_NAME, cmdVec, nRep, x0, y0, psi0, Ts, TCHUNK)

    cmd_F = cmdVec(1);
    cmd_L = cmdVec(2);
    cmd_R = cmdVec(3);
    cmd_S = cmdVec(4);

    data = zeros(nRep,3);

    for k = 1:nRep
        fprintf('Trial %d / %d\n', k, nRep);

        assignin('base', 'cmd_F', cmd_F);
        assignin('base', 'cmd_L', cmd_L);
        assignin('base', 'cmd_R', cmd_R);
        assignin('base', 'cmd_S', cmd_S);

        simIn = Simulink.SimulationInput(MODEL_NAME);

        simIn = simIn.setVariable('cmd_F', cmd_F);
        simIn = simIn.setVariable('cmd_L', cmd_L);
        simIn = simIn.setVariable('cmd_R', cmd_R);
        simIn = simIn.setVariable('cmd_S', cmd_S);

        simIn = simIn.setVariable('x0', x0);
        simIn = simIn.setVariable('y0', y0);
        simIn = simIn.setVariable('psi0', psi0);
        simIn = simIn.setVariable('Ts', Ts);

        simIn = simIn.setModelParameter( ...
            'StopTime', num2str(TCHUNK), ...
            'SaveOutput', 'on', ...
            'ReturnWorkspaceOutputs', 'on');

        simOut = sim(simIn);

        xHistRaw   = simOut.get('x_robot_call');
        yHistRaw   = simOut.get('y_robot_call');
        psiHistRaw = simOut.get('psi_robot_call');

        xHist   = signalToNumeric(xHistRaw);
        yHist   = signalToNumeric(yHistRaw);
        psiHist = signalToNumeric(psiHistRaw);

        if isempty(xHist) || isempty(yHist) || isempty(psiHist)
            error('x_robot_call / y_robot_call / psi_robot_call non trovati o vuoti nel simOut');
        end

        x1   = double(xHist(end));
        y1   = double(yHist(end));
        psi1 = double(psiHist(end));

        fprintf('DEBUG trial %d\n', k);
        fprintf('cmd = [F=%d L=%d R=%d S=%d]\n', cmd_F, cmd_L, cmd_R, cmd_S);
        fprintf('x0=%.3f y0=%.3f psi0=%.3f deg\n', x0, y0, rad2deg(psi0));
        fprintf('x1=%.3f y1=%.3f psi1=%.3f deg\n', x1, y1, rad2deg(psi1));
        fprintf('dx=%.6f dy=%.6f dpsi=%.6f deg\n\n', ...
            x1-x0, y1-y0, rad2deg(wrapToPiLocal(psi1-psi0)));

        dx = x1 - x0;
        dy = y1 - y0;
        dth = wrapToPiLocal(psi1 - psi0);

        data(k,:) = [dx dy dth];
    end
end

function packetData = readPacketDataLocal(simOut)
    packetData = [];
    try
        pd = simOut.get('packet_data');
    catch
        pd = [];
    end

    if isempty(pd)
        try
            if evalin('base', 'exist(''packet_data'',''var'')')
                pd = evalin('base', 'packet_data');
            end
        catch
            pd = [];
        end
    end

    if isempty(pd)
        return
    end

    if isa(pd, 'timeseries')
        packetData = squeeze(pd.Data);
    elseif isstruct(pd) && isfield(pd,'signals')
        packetData = squeeze(pd.signals.values);
    elseif isnumeric(pd)
        packetData = pd;
    end
end

function [dx_body, dy_body] = worldDeltaToBody(dx_world, dy_world, psi_ref)
    c = cos(psi_ref);
    s = sin(psi_ref);

    dx_body =  c*dx_world + s*dy_world;
    dy_body = -s*dx_world + c*dy_world;
end

function a = wrapToPiLocal(a)
    a = mod(a + pi, 2*pi) - pi;
end

function v = signalToNumeric(sig)
    v = [];

    if isempty(sig)
        return
    end

    if isa(sig, 'timeseries')
        v = squeeze(sig.Data);
        return
    end

    if isnumeric(sig)
        v = squeeze(sig);
        return
    end

    if isstruct(sig) && isfield(sig, 'signals') && isfield(sig.signals, 'values')
        v = squeeze(sig.signals.values);
        return
    end

    try
        v = squeeze(sig.Data);
        return
    catch
    end

    try
        v = squeeze(sig.Values.Data);
        return
    catch
    end

    try
        v = squeeze(sig.signals.values);
        return
    catch
    end
end