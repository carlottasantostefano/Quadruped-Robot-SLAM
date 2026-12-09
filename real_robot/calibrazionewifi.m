clc
close all
clear

disp('TEST WIFI STIMA MODELLO DI MOTO - ROBOT REALE')


ROBOT_IP   = "192.168.4.1";
ROBOT_PORT = 5000;
TIMEOUT_S  = 15;


N_RAYS = 21;
scanAnglesDeg = linspace(-90, 90, N_RAYS);
scanAnglesRad = deg2rad(scanAnglesDeg);

RANGE_MIN_M = 0.05;
RANGE_MAX_M = 3.00;


NREP_F = 10;
NREP_L = 10;
NREP_R = 10;

%delay
PAUSE_AFTER_MOVE_S = 0.3;


expectedF = [0.09, 0.00, 0.0];
expectedL = [0.00, 0.00, deg2rad(17.5)];
expectedR = [0.00, 0.00, deg2rad(-17.0)];


% FORWARD
SEARCH_F_DX_M    = -0.05 : 0.0025 : 0.05;
SEARCH_F_DY_M    = -0.03 : 0.0025 : 0.03;
SEARCH_F_DTH_RAD = 0;

% LEFT
SEARCH_L_DX_M    = -0.03 : 0.0025 : 0.03;
SEARCH_L_DY_M    = -0.03 : 0.0025 : 0.03;
SEARCH_L_DTH_RAD = deg2rad(-25 : 0.5 : 25);

% RIGHT
SEARCH_R_DX_M    = -0.03 : 0.0025 : 0.03;
SEARCH_R_DY_M    = -0.03 : 0.0025 : 0.03;
SEARCH_R_DTH_RAD = deg2rad(-25 : 0.5 : 25);


MIN_VALID_RAYS   = 10;
MAX_ACCEPT_SCORE = 0.045;


if exist('t', 'var')
    clear t
end

t = tcpclient(ROBOT_IP, ROBOT_PORT, "Timeout", TIMEOUT_S);
pause(1.0);

disp('Connessione WiFi aperta')
disp('Attivo il robot...')
flushTcpBuffer(t);
sendActiveModeCommand(t);
pause(1.0);

fprintf('\n--- TEST FORWARD ---\n');
dataF = runCalibrationCommand( ...
    t, 'F', NREP_F, PAUSE_AFTER_MOVE_S, ...
    expectedF, scanAnglesRad, RANGE_MIN_M, RANGE_MAX_M, ...
    SEARCH_F_DX_M, SEARCH_F_DY_M, SEARCH_F_DTH_RAD, ...
    MIN_VALID_RAYS, MAX_ACCEPT_SCORE, ...
    "forward");

fprintf('\n--- TEST LEFT ---\n');
dataL = runCalibrationCommand( ...
    t, 'L', NREP_L, PAUSE_AFTER_MOVE_S, ...
    expectedL, scanAnglesRad, RANGE_MIN_M, RANGE_MAX_M, ...
    SEARCH_L_DX_M, SEARCH_L_DY_M, SEARCH_L_DTH_RAD, ...
    MIN_VALID_RAYS, MAX_ACCEPT_SCORE, ...
    "left");

fprintf('\n--- TEST RIGHT ---\n');
dataR = runCalibrationCommand( ...
    t, 'R', NREP_R, PAUSE_AFTER_MOVE_S, ...
    expectedR, scanAnglesRad, RANGE_MIN_M, RANGE_MAX_M, ...
    SEARCH_R_DX_M, SEARCH_R_DY_M, SEARCH_R_DTH_RAD, ...
    MIN_VALID_RAYS, MAX_ACCEPT_SCORE, ...
    "right");

results = struct();

results.FWD_DX_PER_CMD_M    = robustMean(dataF.dx_accepted);
results.FWD_DY_PER_CMD_M    = robustMean(dataF.dy_accepted);
results.FWD_DTH_PER_CMD_RAD = robustMean(dataF.dth_accepted);
results.FWD_DTH_PER_CMD_DEG = rad2deg(results.FWD_DTH_PER_CMD_RAD);

results.LEFT_DX_PER_CMD_M    = robustMean(dataL.dx_accepted);
results.LEFT_DY_PER_CMD_M    = robustMean(dataL.dy_accepted);
results.LEFT_DTH_PER_CMD_RAD = robustMean(dataL.dth_accepted);
results.LEFT_DTH_PER_CMD_DEG = rad2deg(results.LEFT_DTH_PER_CMD_RAD);

results.RIGHT_DX_PER_CMD_M    = robustMean(dataR.dx_accepted);
results.RIGHT_DY_PER_CMD_M    = robustMean(dataR.dy_accepted);
results.RIGHT_DTH_PER_CMD_RAD = robustMean(dataR.dth_accepted);
results.RIGHT_DTH_PER_CMD_DEG = rad2deg(results.RIGHT_DTH_PER_CMD_RAD);


fprintf('RISULTATI FINALI - STIMA PER COMANDO\n');

fprintf('\nFORWARD\n');
fprintf('DX per comando   = %.6f m\n', results.FWD_DX_PER_CMD_M);
fprintf('DY per comando   = %.6f m\n', results.FWD_DY_PER_CMD_M);
fprintf('DTH per comando  = %.6f deg\n', results.FWD_DTH_PER_CMD_DEG);

fprintf('\nLEFT\n');
fprintf('DX per comando   = %.6f m\n', results.LEFT_DX_PER_CMD_M);
fprintf('DY per comando   = %.6f m\n', results.LEFT_DY_PER_CMD_M);
fprintf('DTH per comando  = %.6f deg\n', results.LEFT_DTH_PER_CMD_DEG);

fprintf('\nRIGHT\n');
fprintf('DX per comando   = %.6f m\n', results.RIGHT_DX_PER_CMD_M);
fprintf('DY per comando   = %.6f m\n', results.RIGHT_DY_PER_CMD_M);
fprintf('DTH per comando  = %.6f deg\n', results.RIGHT_DTH_PER_CMD_DEG);


save('motion_calibration_real_robot_wifi.mat', ...
    'results', 'dataF', 'dataL', 'dataR', ...
    'scanAnglesDeg', ...
    'expectedF', 'expectedL', 'expectedR');

disp('File salvato: motion_calibration_real_robot_wifi.mat')


figure('Name','Calibration real robot WiFi','Color','w');

subplot(3,1,1)
plot(dataF.dx_all, 'o-', 'LineWidth', 1.2)
grid on
ylabel('dx [m]')
title('FORWARD: dx stimato per trial')

subplot(3,1,2)
plot(rad2deg(dataL.dth_all), 'o-', 'LineWidth', 1.2)
hold on
plot(rad2deg(dataR.dth_all), 'o-', 'LineWidth', 1.2)
grid on
ylabel('dtheta [deg]')
legend('LEFT','RIGHT')
title('TURN: dtheta stimato per trial')

subplot(3,1,3)
plot(dataF.score_all, 'o-', 'LineWidth', 1.2)
hold on
plot(dataL.score_all, 'o-', 'LineWidth', 1.2)
plot(dataR.score_all, 'o-', 'LineWidth', 1.2)
grid on
ylabel('score')
xlabel('trial')
legend('F','L','R')
title('Score per trial')


clear t
disp('Test WiFi completo finito')



function out = runCalibrationCommand( ...
    t, cmdChar, nRep, pauseAfterMoveS, ...
    expected, scanAnglesRad, rangeMinM, rangeMaxM, ...
    searchDxM, searchDyM, searchDthRad, ...
    minValidRays, maxAcceptScore, modeName)

    dx_all = nan(nRep,1);
    dy_all = nan(nRep,1);
    dth_all = nan(nRep,1);
    score_all = nan(nRep,1);
    accepted_all = false(nRep,1);
    edgeHit_all = false(nRep,1);
    nValid0_all = zeros(nRep,1);
    nValid1_all = zeros(nRep,1);

    for k = 1:nRep
     
        fprintf('TRIAL %d / %d | CMD=%s | MODE=%s\n', k, nRep, cmdChar, modeName);

        flushTcpBuffer(t);
        scan0 = requestValidScan(t, numel(scanAnglesRad), rangeMinM, rangeMaxM);

        fprintf('Invio comando %s\n', cmdChar);
        flushTcpBuffer(t);
        sendRobotMoveCommand(t, cmdChar);
        pause(pauseAfterMoveS);

        flushTcpBuffer(t);
        scan1 = requestValidScan(t, numel(scanAnglesRad), rangeMinM, rangeMaxM);

        nValid0 = sum(isfinite(scan0));
        nValid1 = sum(isfinite(scan1));

        nValid0_all(k) = nValid0;
        nValid1_all(k) = nValid1;

        fprintf('Numero raggi validi scan0: %d / %d\n', nValid0, numel(scan0));
        fprintf('Numero raggi validi scan1: %d / %d\n', nValid1, numel(scan1));

        if nValid0 < minValidRays || nValid1 < minValidRays
            fprintf('TRIAL SCARTATO: troppo pochi raggi validi\n');
            continue
        end

        [dxEst, dyEst, dthEst, bestScore, edgeInfo] = estimateRelativeMotionFromScans( ...
            scan0, scan1, scanAnglesRad, expected, ...
            searchDxM, searchDyM, searchDthRad);

        edgeHit = edgeInfo.edgeDx || edgeInfo.edgeDy || edgeInfo.edgeDth;

        isAccepted = isfinite(bestScore) && ...
                     bestScore <= maxAcceptScore && ...
                     ~edgeHit;

        switch lower(modeName)
            case "forward"
                isAccepted = isAccepted && abs(dyEst) <= 0.03;

            case "left"
                isAccepted = isAccepted && abs(dxEst) <= 0.05 && abs(dyEst) <= 0.05;

            case "right"
                isAccepted = isAccepted && abs(dxEst) <= 0.05 && abs(dyEst) <= 0.05;
        end

        fprintf('MOTO ATTESO  -> dx=%.4f m | dy=%.4f m | dth=%.2f deg\n', ...
            expected(1), expected(2), rad2deg(expected(3)));
        fprintf('MOTO STIMATO -> dx=%.4f m | dy=%.4f m | dth=%.2f deg\n', ...
            dxEst, dyEst, rad2deg(dthEst));
        fprintf('BEST SCORE   -> %.6f | accepted=%d\n', bestScore, isAccepted);
        fprintf('EDGE HIT     -> dx=%d | dy=%d | dth=%d\n', ...
            edgeInfo.edgeDx, edgeInfo.edgeDy, edgeInfo.edgeDth);

        dx_all(k) = dxEst;
        dy_all(k) = dyEst;
        dth_all(k) = dthEst;
        score_all(k) = bestScore;
        accepted_all(k) = isAccepted;
        edgeHit_all(k) = edgeHit;
    end

    out = struct();
    out.dx_all = dx_all;
    out.dy_all = dy_all;
    out.dth_all = dth_all;
    out.score_all = score_all;
    out.accepted_all = accepted_all;
    out.edgeHit_all = edgeHit_all;
    out.nValid0_all = nValid0_all;
    out.nValid1_all = nValid1_all;

    out.dx_accepted  = dx_all(accepted_all);
    out.dy_accepted  = dy_all(accepted_all);
    out.dth_accepted = dth_all(accepted_all);
end

function sendRobotMoveCommand(t, cmdChar)
    switch upper(cmdChar)
        case 'F'
            cmdByte = uint8(80);   % requestCrawlForward
        case 'L'
            cmdByte = uint8(88);   % requestTurnLeft
        case 'R'
            cmdByte = uint8(90);   % requestTurnRight
        otherwise
            error('Comando non valido: %s', cmdChar);
    end

    pkt = uint8([128, cmdByte, 129]);
    write(t, pkt);

    waitRobotOrderDone(t, 25);
end

function scan = requestValidScan(t, nRays, rangeMinM, rangeMaxM)
    write(t, uint8([128, 40, 129]));   % requestScanPacket custom
    scan = waitValidScan(t, nRays, rangeMinM, rangeMaxM);
end

function scan = waitValidScan(t, nRays, rangeMinM, rangeMaxM)
    line = readTextLineTimeoutWiFi(t, 15);

    fprintf('RAW LINE RX: %s\n', line);

    packet = readPacketLineFromText(line, nRays);
    if isempty(packet)
        error('Pacchetto PKT non valido ricevuto');
    end

    rangesMM = packet(1:nRays);
    packetReady = packet(end);

    fprintf('packetReady = %d\n', packetReady);
    fprintf('rangesMM raw = ');
    disp(rangesMM)

    if packetReady ~= 1
        error('packetReady diverso da 1');
    end

    if any(~isfinite(rangesMM))
        error('Pacchetto PKT con NaN');
    end

    rangesM = rangesMM / 1000.0;

    fprintf('rangesM raw = ');
    disp(rangesM)

    invalidMask = (rangesMM >= 9000) | (rangesM < rangeMinM) | (rangesM > rangeMaxM);

    fprintf('invalidMask = ');
    disp(invalidMask)

    rangesM(invalidMask) = NaN;

    fprintf('rangesM final = ');
    disp(rangesM)

    scan = rangesM(:)';
end

function packet = readPacketLineFromText(line, nRays)
    packet = [];

    line = strtrim(string(line));

    if strlength(line) == 0
        return
    end

    if ~startsWith(line, "PKT")
        return
    end

    parts = split(line, ',');

    if numel(parts) ~= (nRays + 2)
        return
    end

    vals = nan(1, nRays + 1);

    for i = 2:numel(parts)
        vals(i-1) = str2double(parts{i});
    end

    if any(isnan(vals))
        return
    end

    packet = vals;
end

function [dxBest, dyBest, dthBest, bestScore, edgeInfo] = estimateRelativeMotionFromScans( ...
    scan0, scan1, scanAnglesRad, expected, ...
    searchDxM, searchDyM, searchDthRad)

    dx0  = expected(1);
    dy0  = expected(2);
    dth0 = expected(3);

    pts0 = scanToPoints(scan0, scanAnglesRad);
    pts1 = scanToPoints(scan1, scanAnglesRad);

    dxBest = NaN;
    dyBest = NaN;
    dthBest = NaN;
    bestScore = inf;

    bestIx = NaN;
    bestIy = NaN;
    bestIth = NaN;

    for ith = 1:numel(searchDthRad)
        dth = searchDthRad(ith);

        for ix = 1:numel(searchDxM)
            for iy = 1:numel(searchDyM)
                dxTry  = dx0 + searchDxM(ix);
                dyTry  = dy0 + searchDyM(iy);
                dthTry = dth0 + dth;

                pts1Warp = transformPoints2D(pts1, dxTry, dyTry, dthTry);
                score = simplePointSetScore(pts0, pts1Warp);

                if score < bestScore
                    bestScore = score;
                    dxBest = dxTry;
                    dyBest = dyTry;
                    dthBest = dthTry;
                    bestIx = ix;
                    bestIy = iy;
                    bestIth = ith;
                end
            end
        end
    end

    edgeInfo = struct();

    if numel(searchDxM) <= 1
        edgeInfo.edgeDx = false;
    else
        edgeInfo.edgeDx = (bestIx == 1) || (bestIx == numel(searchDxM));
    end

    if numel(searchDyM) <= 1
        edgeInfo.edgeDy = false;
    else
        edgeInfo.edgeDy = (bestIy == 1) || (bestIy == numel(searchDyM));
    end

    if numel(searchDthRad) <= 1
        edgeInfo.edgeDth = false;
    else
        edgeInfo.edgeDth = (bestIth == 1) || (bestIth == numel(searchDthRad));
    end
end

function pts = scanToPoints(ranges, anglesRad)
    valid = isfinite(ranges);
    x = ranges(valid)' .* cos(anglesRad(valid)');
    y = ranges(valid)' .* sin(anglesRad(valid)');
    pts = [x y];
end

function ptsOut = transformPoints2D(ptsIn, dx, dy, dth)
    c = cos(dth);
    s = sin(dth);
    R = [c -s; s c];

    ptsOut = (R * ptsIn')';
    ptsOut(:,1) = ptsOut(:,1) + dx;
    ptsOut(:,2) = ptsOut(:,2) + dy;
end

function score = simplePointSetScore(ptsRef, ptsQry)
    n = size(ptsQry,1);

    if isempty(ptsRef) || isempty(ptsQry)
        score = inf;
        return
    end

    d = nan(n,1);

    for i = 1:n
        diffs = ptsRef - ptsQry(i,:);
        d2 = diffs(:,1).^2 + diffs(:,2).^2;
        d(i) = sqrt(min(d2));
    end

    d = d(isfinite(d));

    if isempty(d)
        score = inf;
        return
    end

    d = sort(d);

    keepN = round(0.8 * numel(d));
    keepN = max(1, keepN);
    keepN = min(numel(d), keepN);

    d = d(1:keepN);

    score = mean(d, 'omitnan');
end

function m = robustMean(x)
    x = x(isfinite(x));

    if isempty(x)
        m = NaN;
        return
    end

    medx = median(x);
    madx = median(abs(x - medx));

    if madx < 1e-9
        m = mean(x);
        return
    end

    mask = abs(x - medx) <= 3 * 1.4826 * madx;
    x2 = x(mask);

    if isempty(x2)
        m = mean(x);
    else
        m = mean(x2);
    end
end

function waitRobotOrderDone(t, timeoutSec)
    t0 = tic;
    buffer = uint8([]);

    while toc(t0) < timeoutSec
        n = t.NumBytesAvailable;

        if n > 0
            data = read(t, n, "uint8");
            buffer = [buffer; data(:)]; 

            fprintf('Byte durante waitRobotOrderDone: ');
            disp(data(:)')

            % cerca esplicitamente il pattern [128 23 129]
            if numel(buffer) >= 3
                for i = 1:(numel(buffer)-2)
                    pkt = buffer(i:i+2);

                    if isequal(pkt(:)', uint8([128 21 129]))
                        disp('-> orderStart ricevuto')
                    end

                    if isequal(pkt(:)', uint8([128 23 129]))
                        disp('-> orderDone ricevuto')
                        return
                    end
                end
            end
        end

        pause(0.05)
    end

    error('Timeout in attesa di orderDone');
end

function line = readTextLineTimeoutWiFi(t, timeoutSec)
    t0 = tic;
    buffer = "";

    while toc(t0) < timeoutSec
        n = t.NumBytesAvailable;

        if n > 0
            data = read(t, n, "uint8");
            buffer = buffer + string(char(data));

            if contains(buffer, newline) || contains(buffer, char(10))
                parts = splitlines(buffer);
                for k = 1:numel(parts)
                    s = strtrim(parts(k));
                    if strlength(s) > 0
                        line = char(s);
                        return
                    end
                end
            end
        end

        pause(0.1)
    end

    error('Timeout: nessuna risposta testuale ricevuta');
end

function flushTcpBuffer(t)
    while t.NumBytesAvailable > 0
        read(t, t.NumBytesAvailable, "uint8");
        pause(0.05)
    end
end

function sendActiveModeCommand(t)
    pkt = uint8([128, 92, 129]);
    write(t, pkt);
    waitRobotOrderDone(t, 25);
end