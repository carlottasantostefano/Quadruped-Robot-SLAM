clc
close all
clear
rng(1);

disp('SCRIPT PARTITO - SLAM MAP MATCH 21 RAGGI WIFI')


ROBOT_IP   = "192.168.4.1";
ROBOT_PORT = 5000;
TIMEOUT_S  = 15;

N_RAYS = 21;
scanAnglesDeg = linspace(-90, 90, N_RAYS);
scanAnglesRad = deg2rad(scanAnglesDeg);

MAX_CYCLES = 140;
TCHUNK_MS  = 7000;
TCHUNK     = TCHUNK_MS / 1000.0;

x0   = 1.0;
y0   = 0.8;
psi0 = 0.0;
cmd_send_F = 0;
cmd_send_L = 0;
cmd_send_R = 0;
cmd_send_S = 1;

%range sensore
RANGE_MIN = 0.10;
RANGE_MAX = 2.0;

%mappa
MAP_RES      = 40;
MAP_SIZE_M   = [5 5];
MAP_ORIGIN_M = [0 0];

P_OCC_TH  = 0.55;
P_FREE_TH = 0.45;

L_OCC        = log(0.92/0.08);
L_FREE_HIT   = log(0.44/0.56);
L_FREE_NOHIT = log(0.49/0.51);
L_MIN  = -8;
L_MAX  =  8;

map.res     = MAP_RES;
map.size_m  = MAP_SIZE_M;
map.origin  = MAP_ORIGIN_M;
map.W       = round(MAP_SIZE_M(1) * MAP_RES);
map.H       = round(MAP_SIZE_M(2) * MAP_RES);
map.logodds = zeros(map.H, map.W);

%file modello di moto
if ~exist('motion_calibration_real_robot_wifi.mat', 'file')
    error('Manca motion_calibration_real_robot_wifi.mat');
end
load('motion_calibration_real_robot_wifi.mat', 'results');

USE_MOTION_MODEL_DISTURBANCE = false;

%parametri map matching
USE_MAP_MATCH = true;

BOOTSTRAP_MIN_CYCLES      = 5;
MIN_VALID_BEAMS_FOR_MATCH = 7;

MIN_FEATURE_BEAMS   = 4;
MIN_STRUCTURE_SCORE = 0.10;

SEARCH_YAW_ONLY = deg2rad(-1.5:0.5:1.5);
TOPK_YAW = 3;

MAX_TRANSL_FROM_VOTES = 0.012;
MIN_VOTE_BEAMS = 4;

REFINE_DFWD = -0.010:0.0025:0.010;
REFINE_DLAT = -0.010:0.0025:0.010;
REFINE_DTH  = deg2rad(-0.8:0.2:0.8);

MATCH_GAIN_MIN       = 0.0050;
MATCH_GAIN_REL_MIN   = 0.24;

MATCH_GATE_DXY_M   = 0.010;
MATCH_GATE_DTH_RAD = deg2rad(1.0);

MAX_FWD_CORR_CORRIDOR = 0.0020;
MAX_LAT_CORR_CORRIDOR = 0.0120;

CORRIDOR_FRONT_MIN    = 1.10;
CORRIDOR_SIDE_MAX     = 0.90;
CORRIDOR_SYM_DIFF_MAX = 0.20;
CORRIDOR_STRUCT_MAX   = 0.22;

LAMBDA_POS = 0.22;
LAMBDA_ANG = 0.0025;

REFMAP_MIN_OCC_CELLS = 180;
REFMAP_REFRESH_EVERY = 30;

MATCH_EVERY_N_CYCLES = 1;

LOCAL_MAP_RADIUS_M = 1.8;
LOCAL_MAP_MIN_OCC  = 15;
LOCAL_MAP_MIN_FREE = 40;

refModel = [];
refMapReady = false;
cyclesSinceRefRefresh = 0;

%stato robot
pose_est  = [x0; y0; psi0];
pose_pred = [x0; y0; psi0];

has_prediction = false;
pose_pred_next = [x0; y0; psi0];

traj_est = pose_est(1:2).';

figure('Name','SLAM ROBOT REALE 21 WIFI','Color','w');

hImg = imagesc(displayMap(map, P_FREE_TH, P_OCC_TH));
axis equal tight
colormap(gray)
hold on
set(gca, 'YDir', 'normal');
xlim([1 map.W]);
ylim([1 map.H]);

hTrajEst  = plot([], [], 'b--', 'LineWidth', 2.0);
hRobotEst = plot(nan, nan, 'bo', 'MarkerSize', 8, 'LineWidth', 2);
hHeadEst  = plot([nan nan], [nan nan], 'b-', 'LineWidth', 2);

title('SLAM ROBOT REALE 21 WIFI')


turn_mode = 0;
turn_cycles = 0;
forward_cycles = 0;

MIN_TURN_CYCLES = 1;
MIN_FWD_CYCLES  = 1;

stuck_counter = 0;
prev_ranges_meas = [];
STUCK_RANGE_EPS = 0.015;
STUCK_FRONT_TH  = 1.00;
STUCK_CYCLES_TH = 3;
force_unstick_stop = false;

%connessione wifi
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


ranges_meas = requestValidScan(t, N_RAYS, RANGE_MIN, RANGE_MAX);


for cycle = 1:MAX_CYCLES

    
    fprintf('CYCLE %d\n', cycle);
    fprintf('COMANDO CHE HA GENERATO QUESTA SCANSIONE -> %s\n', ...
        commandToString(cmd_send_F, cmd_send_L, cmd_send_R, cmd_send_S));

    
    ranges_meas(ranges_meas < RANGE_MIN) = NaN;
    ranges_meas(ranges_meas > RANGE_MAX) = RANGE_MAX;
    


    if has_prediction
        pose_pred = pose_pred_next;
    else
        pose_pred = pose_est;
    end

    pose_pred = clampPoseToMap(pose_pred, map);

    %map match
    pose_match = pose_pred;
    matchAccepted = false;
    angleOnlyAccepted = false;
    matchGain = nan;
    relGain = nan;
    scoreGap = nan;
    dxy_match = nan;
    dth_match = nan;

    localRefModel = buildLocalReferenceModel( ...
        map, pose_pred, LOCAL_MAP_RADIUS_M, P_FREE_TH, P_OCC_TH);

    localMapReady = ~isempty(localRefModel) && ...
                    (localRefModel.nOcc  >= LOCAL_MAP_MIN_OCC) && ...
                    (localRefModel.nFree >= LOCAL_MAP_MIN_FREE);

    validRanges = ranges_meas(isfinite(ranges_meas) & ranges_meas < RANGE_MAX-0.05);
    enoughBeams = numel(validRanges) >= MIN_VALID_BEAMS_FOR_MATCH;

    [beamWeightsAll, nFeatureBeams, structureScore] = computeBeamWeights(ranges_meas, RANGE_MAX);

    enoughStructure = ...
        (nFeatureBeams >= MIN_FEATURE_BEAMS) || ...
        (structureScore >= MIN_STRUCTURE_SCORE);

    midRay = ceil(N_RAYS/2);
    idxFrontCorr = max(1,midRay-1):min(N_RAYS,midRay+1);
    idxLeftCorr  = min(N_RAYS,midRay+2):N_RAYS;
    idxRightCorr = 1:max(1,midRay-2);

    frontCorr = minFiniteOrInf(ranges_meas(idxFrontCorr));
    leftCorr  = minFiniteOrInf(ranges_meas(idxLeftCorr));
    rightCorr = minFiniteOrInf(ranges_meas(idxRightCorr));

    corridorLike = ...
        (frontCorr >= CORRIDOR_FRONT_MIN) && ...
        (leftCorr  <= CORRIDOR_SIDE_MAX) && ...
        (rightCorr <= CORRIDOR_SIDE_MAX) && ...
        (abs(leftCorr - rightCorr) <= CORRIDOR_SYM_DIFF_MAX) && ...
        (structureScore <= CORRIDOR_STRUCT_MAX);

    DO_MATCH_THIS_CYCLE = mod(cycle, MATCH_EVERY_N_CYCLES) == 0;

    idxMatch = find(isfinite(ranges_meas) & ...
                    ranges_meas > RANGE_MIN+0.02 & ...
                    ranges_meas < RANGE_MAX-0.05);

    if USE_MAP_MATCH && DO_MATCH_THIS_CYCLE && cycle >= BOOTSTRAP_MIN_CYCLES && ...
       localMapReady && enoughBeams && enoughStructure && numel(idxMatch) >= 7

        ranges_match  = ranges_meas(idxMatch);
        angles_match  = scanAnglesRad(idxMatch);
        weights_match = beamWeightsAll(idxMatch);

        baseScore = scorePoseHybrid( ...
            localRefModel, localRefModel, pose_pred, ...
            angles_match, ranges_match, weights_match, RANGE_MAX);

        [candidatePoses, yawScores] = generatePoseCandidatesYawThenShift( ...
            localRefModel, pose_pred, angles_match, ranges_match, weights_match, ...
            RANGE_MAX, SEARCH_YAW_ONLY, TOPK_YAW, MAX_TRANSL_FROM_VOTES, MIN_VOTE_BEAMS);

        pose_best = pose_pred;
        bestScore = inf;
        bestGap = 0;
        bestCandIdx = 1;

        for k = 1:size(candidatePoses,2)
            pose0 = candidatePoses(:,k);

            [pose_refined, score_refined, ~, gap_refined] = localPoseSearchHybridGap( ...
                localRefModel, localRefModel, pose0, ...
                angles_match, ranges_match, weights_match, ...
                REFINE_DFWD, REFINE_DLAT, REFINE_DTH, RANGE_MAX, ...
                LAMBDA_POS, LAMBDA_ANG);

            if score_refined < bestScore
                bestScore = score_refined;
                pose_best = pose_refined;
                bestGap = gap_refined;
                bestCandIdx = k;
            end
        end

        scoreGap = bestGap;
        matchGain = baseScore - bestScore;

        if isfinite(baseScore)
            relGain = matchGain / max(baseScore, 1e-6);
        else
            relGain = 0;
        end

        dxy_match = norm(pose_best(1:2) - pose_pred(1:2));
        dth_match = abs(wrapToPiLocal(pose_best(3) - pose_pred(3)));

        dpos_w_match = pose_best(1:2) - pose_pred(1:2);
        cth = cos(pose_pred(3));
        sth = sin(pose_pred(3));

        dx_body_match =  cth*dpos_w_match(1) + sth*dpos_w_match(2);
        dy_body_match = -sth*dpos_w_match(1) + cth*dpos_w_match(2);

        degenerateMatch = ...
            ~isfinite(baseScore) || ~isfinite(bestScore) || ~isfinite(scoreGap) || ...
            (baseScore >= 999) || (bestScore >= 999) || ...
            (baseScore <= 1e-6) || (bestScore <= 1e-6);

        fprintf('YAW CANDS -> n=%d | bestYawScore=%.6f | chosenIdx=%d\n', ...
            size(candidatePoses,2), yawScores(1), bestCandIdx);
        fprintf('MATCH SCORE -> base=%.6f | best=%.6f | gain=%.6f | gap=%.6f\n', ...
            baseScore, bestScore, matchGain, scoreGap);
        fprintf('BEST CAND  -> dxy=%.4f m | dth=%.3f deg\n', ...
            dxy_match, rad2deg(wrapToPiLocal(pose_best(3)-pose_pred(3))));
        fprintf('PRED->BEST -> dx=%.4f dy=%.4f\n', ...
            pose_best(1)-pose_pred(1), pose_best(2)-pose_pred(2));

        matchAccepted = false;
        angleOnlyAccepted = false;

        if ~degenerateMatch && ...
           isfinite(matchGain) && isfinite(relGain) && ...
           isfinite(dxy_match) && isfinite(dth_match) && ...
           isfinite(scoreGap) && ...
           (dxy_match <= 0.010) && ...
           (dth_match <= deg2rad(1.0)) && ...
           (matchGain >= 0.0050) && ...
           (relGain >= 0.24) && ...
           (scoreGap >= 0.00005)

            matchAccepted = true;
        end

        if ~matchAccepted && ...
           ~degenerateMatch && ...
           isfinite(matchGain) && isfinite(relGain) && ...
           isfinite(dxy_match) && isfinite(dth_match) && ...
           isfinite(scoreGap) && ...
           (dxy_match <= 0.0020) && ...
           (dth_match >= deg2rad(0.5)) && ...
           (dth_match <= deg2rad(0.8)) && ...
           (matchGain >= 0.0080) && ...
           (relGain >= 0.35) && ...
           (scoreGap >= 0.00020)
        
            angleOnlyAccepted = true;
        end

        if ~matchAccepted && ...
           ~degenerateMatch && ...
           isfinite(matchGain) && isfinite(relGain) && ...
           isfinite(dxy_match) && isfinite(dth_match) && ...
           isfinite(scoreGap) && ...
           (dxy_match <= 0.0035) && ...
           (dth_match >= deg2rad(0.3)) && ...
           (dth_match <= deg2rad(0.9)) && ...
           (matchGain >= 0.0060) && ...
           (relGain >= 0.30)

            angleOnlyAccepted = true;
        end

        if matchAccepted || angleOnlyAccepted
            pose_match = pose_best;
        end
    end

    
%fusione pose
    pose_est = pose_pred;

    hasUsableMatch = isfinite(matchGain) && isfinite(relGain) && ...
                     isfinite(dxy_match) && isfinite(dth_match) && ...
                     isfinite(scoreGap);

    if hasUsableMatch && matchAccepted

        if corridorLike
            pose_est = fusePoseCorridorAware(pose_pred, pose_match, 0.45, 0.30);
        else
            alphaPosUse = 0.50;
            alphaAngUse = 0.30;

            if matchGain >= 0.007 && relGain >= 0.30
                alphaPosUse = 0.60;
                alphaAngUse = 0.40;
            end

            if matchGain >= 0.012 && relGain >= 0.45
                alphaPosUse = 0.70;
                alphaAngUse = 0.50;
            end

            pose_est = fusePoses(pose_pred, pose_match, alphaPosUse, alphaAngUse);
        end

    elseif hasUsableMatch && angleOnlyAccepted
        pose_est = pose_pred;
        pose_est(3) = angleLerp(pose_pred(3), pose_match(3), 0.55);
    end

    pose_est = clampPoseToMap(pose_est, map);
    pose_est(3) = wrapToPiLocal(pose_est(3));

  %aggiornamento mappa
    pose_for_map = pose_pred;

    if matchAccepted
        if corridorLike
            pose_for_map = pose_pred;
            pose_for_map(3) = pose_est(3);
        else
            pose_for_map = pose_est;
        end
    elseif angleOnlyAccepted
        pose_for_map = pose_pred;
        pose_for_map(3) = pose_est(3);
    end

    map = updateScanDiscrete(map, pose_for_map, scanAnglesDeg, ranges_meas, ...
        L_FREE_HIT, L_FREE_NOHIT, L_OCC, L_MIN, L_MAX, RANGE_MAX);

    cyclesSinceRefRefresh = cyclesSinceRefRefresh + 1;
    occCount = nnz((1 ./ (1 + exp(-map.logodds))) >= P_OCC_TH);

    refRefreshAllowed = false;

    if ~refMapReady
        if cycle >= 15 && occCount >= 220
            refRefreshAllowed = true;
        end
    elseif cyclesSinceRefRefresh >= 30
        if (matchAccepted || angleOnlyAccepted) && ...
           isfinite(matchGain) && isfinite(relGain) && ...
           (matchGain >= 0.007) && ...
           (relGain   >= 0.30) && ...
           (dth_match <= deg2rad(1.0))
            refRefreshAllowed = true;
        end
    end

    if occCount >= 220 && refRefreshAllowed
        refModel = buildReferenceModelHybrid(map, P_FREE_TH, P_OCC_TH);
        fprintf('REF MAP -> occ=%d | free=%d\n', refModel.nOcc, refModel.nFree);

        refMapReady = true;
        cyclesSinceRefRefresh = 0;
    end

  
    traj_est(end+1,:)  = pose_est(1:2).';

    fprintf('PRED -> x=%.3f y=%.3f psi=%.2f deg\n', pose_pred(1), pose_pred(2), rad2deg(pose_pred(3)));
    fprintf('EST  -> x=%.3f y=%.3f psi=%.2f deg\n', pose_est(1), pose_est(2), rad2deg(pose_est(3)));

    
    if ~isempty(prev_ranges_meas)
        diff_scan = abs(ranges_meas - prev_ranges_meas);
        diff_valid = diff_scan(isfinite(diff_scan));
    
        if isempty(diff_valid)
            same_scan = false;
        else
            same_scan = mean(diff_valid) < STUCK_RANGE_EPS;
        end
    
        front_idx = max(1,ceil(N_RAYS/2)-2):min(N_RAYS,ceil(N_RAYS/2)+2);
        front_now = minFiniteOrInf(ranges_meas(front_idx));
    
        trying_forward = (cmd_send_F > 0.5);
    
        if trying_forward && same_scan && front_now < STUCK_FRONT_TH
            stuck_counter = stuck_counter + 1;
        else
            stuck_counter = 0;
        end
    end

    prev_ranges_meas = ranges_meas;

   %decisione comando
    if force_unstick_stop
        cmd_next_F = 0;
        cmd_next_L = 0;
        cmd_next_R = 0;
        cmd_next_S = 1;

        force_unstick_stop = false;
        turn_mode = 0;
        turn_cycles = 0;
        forward_cycles = 0;

        fprintf('ANTI-BLOCCO -> STOP forzato\n');

    elseif stuck_counter >= STUCK_CYCLES_TH
        cmd_next_F = 0;
        cmd_next_L = 0;
        cmd_next_R = 0;
        cmd_next_S = 1;

        force_unstick_stop = true;
        stuck_counter = 0;
        turn_mode = 0;
        turn_cycles = 0;
        forward_cycles = 0;

        fprintf('ANTI-BLOCCO ATTIVATO -> scan quasi invariata con F, preparo sblocco\n');

    else
        [cmd_next_F, cmd_next_L, cmd_next_R, cmd_next_S, ...
         turn_mode, turn_cycles, forward_cycles] = ...
         decideCommandFromScanStateful(ranges_meas, turn_mode, turn_cycles, forward_cycles, ...
                                       MIN_TURN_CYCLES, MIN_FWD_CYCLES);
    end

    fprintf('NUOVO COMANDO DECISO DAL PC -> %s\n', ...
        commandToString(cmd_next_F, cmd_next_L, cmd_next_R, cmd_next_S));

   %prediction prossimo ciclo
    [dx_b, dy_b, dth] = motionFromCommandModel( ...
        cmd_next_F, cmd_next_L, cmd_next_R, cmd_next_S, results);

    if USE_MOTION_MODEL_DISTURBANCE
        if cmd_send_F > 0.5
            dx_b = 0.999 * dx_b;
            dy_b = dy_b + 0.00005;
            dth  = dth + deg2rad(0.01);

        elseif cmd_send_L > 0.5
            dx_b = dx_b + 0.00002;
            dy_b = dy_b + 0.00002;
            dth  = 0.999 * dth + deg2rad(0.01);

        elseif cmd_send_R > 0.5
            dx_b = dx_b - 0.00002;
            dy_b = dy_b + 0.00002;
            dth  = 1.001 * dth - deg2rad(0.01);
        end

        dx_b = dx_b + 0.00005 * randn();
        dy_b = dy_b + 0.00005 * randn();
        dth  = dth  + deg2rad(0.01) * randn();
    end

    pose_pred_next = integratePose(pose_est, dx_b, dy_b, dth);
    pose_pred_next = clampPoseToMap(pose_pred_next, map);
    has_prediction = true;

    cmd_send_F = cmd_next_F;
    cmd_send_L = cmd_next_L;
    cmd_send_R = cmd_next_R;
    cmd_send_S = cmd_next_S;

    fprintf('COMANDO INVIATO AL ROBOT -> %s\n', ...
        commandToString(cmd_send_F, cmd_send_L, cmd_send_R, cmd_send_S));

    sendRobotMoveCommand(t, ...
        commandToString(cmd_send_F, cmd_send_L, cmd_send_R, cmd_send_S));

    pause(0.3);

    ranges_meas = requestValidScan(t, N_RAYS, RANGE_MIN, RANGE_MAX);

    %grafico
    if mod(cycle,2)==0 || cycle==1
        img = displayMap(map, P_FREE_TH, P_OCC_TH);
        set(hImg, 'CData', img);

        traj_est_x = (traj_est(:,1)-map.origin(1))*map.res;
        traj_est_y = (traj_est(:,2)-map.origin(2))*map.res;
        set(hTrajEst, 'XData', traj_est_x, 'YData', traj_est_y);

        [rxE, ryE, hxE, hyE] = poseToPlotData(pose_est, map);

        set(hRobotEst, 'XData', rxE, 'YData', ryE);
        set(hHeadEst,  'XData', [rxE hxE], 'YData', [ryE hyE]);

        title(sprintf('SLAM ROBOT REALE 21 WIFI - cycle %d', cycle))
        drawnow limitrate nocallbacks;
    end
end



fprintf('SLAM REALE WIFI TERMINATO\n');

clear t



function [dx_b, dy_b, dth] = motionFromCommandModel(cmd_F, cmd_L, cmd_R, cmd_S, results)
    dx_b = 0; dy_b = 0; dth = 0;

    if cmd_F > 0.5
        dx_b = results.FWD_DX_PER_CMD_M;
        dy_b = results.FWD_DY_PER_CMD_M;
        dth  = 0.92*results.FWD_DTH_PER_CMD_RAD;
    elseif cmd_L > 0.5
        dx_b = results.LEFT_DX_PER_CMD_M;
        dy_b = results.LEFT_DY_PER_CMD_M;
        dth  = 0.92*results.LEFT_DTH_PER_CMD_RAD;
    elseif cmd_R > 0.5
        dx_b = results.RIGHT_DX_PER_CMD_M;
        dy_b = results.RIGHT_DY_PER_CMD_M;
        dth  = 0.92*results.RIGHT_DTH_PER_CMD_RAD;
    elseif cmd_S > 0.5
        dx_b = 0; dy_b = 0; dth = 0;
    end
end

function pose_out = fusePoses(pose_pred, pose_match, alpha_pos, alpha_ang)
    dpos_w = pose_match(1:2) - pose_pred(1:2);

    ct = cos(pose_pred(3));
    st = sin(pose_pred(3));

    dx_body =  ct*dpos_w(1) + st*dpos_w(2);
    dy_body = -st*dpos_w(1) + ct*dpos_w(2);

    dx_body_f = alpha_pos * dx_body;
    dy_body_f = alpha_pos * dy_body;

    dx_w =  ct*dx_body_f - st*dy_body_f;
    dy_w =  st*dx_body_f + ct*dy_body_f;

    pose_out = pose_pred;
    pose_out(1) = pose_pred(1) + dx_w;
    pose_out(2) = pose_pred(2) + dy_w;
    pose_out(3) = angleLerp(pose_pred(3), pose_match(3), alpha_ang);
end

function map = updateScanDiscrete(map, pose, thetaDeg, ranges, L_FREE_HIT, L_FREE_NOHIT, L_OCC, L_MIN, L_MAX, RANGE_MAX)

    for i = 1:length(ranges)
        r_meas = ranges(i);

        if ~isfinite(r_meas)
            r = RANGE_MAX;
            isHit = false;
        else
            r = r_meas;
            if r <= 0
                continue
            end
            isHit = (r < RANGE_MAX - 0.05);
        end

        phi = pose(3) + deg2rad(thetaDeg(i));

        x0 = pose(1);
        y0 = pose(2);
        x1 = x0 + r*cos(phi);
        y1 = y0 + r*sin(phi);

        c0 = worldToCell(map, [x0 y0]);
        if any(isnan(c0))
            continue
        end

        x1 = min(max(x1, map.origin(1) + 1e-6), map.origin(1) + map.size_m(1) - 1e-6);
        y1 = min(max(y1, map.origin(2) + 1e-6), map.origin(2) + map.size_m(2) - 1e-6);

        c1 = worldToCell(map, [x1 y1]);
        if any(isnan(c1))
            continue
        end

        cells = bresenham(c0(1), c0(2), c1(1), c1(2));
        if isempty(cells)
            continue
        end

        nCells = size(cells,1);

        if isHit
            free_last_idx = max(1, nCells - 2);
            L_FREE_USE = L_FREE_HIT;
        else
            free_last_idx = nCells;
            L_FREE_USE = L_FREE_NOHIT;
        end

        for k = 1:free_last_idx
            x = cells(k,1);
            y = cells(k,2);
            if inBounds(map, x, y)
                map.logodds(y,x) = min(max(map.logodds(y,x) + L_FREE_USE, L_MIN), L_MAX);
            end
        end

        if isHit
            occ_idx_start = max(1, nCells - 1);
            for k = occ_idx_start:nCells
                x_occ = cells(k,1);
                y_occ = cells(k,2);
                if inBounds(map, x_occ, y_occ)
                    map.logodds(y_occ,x_occ) = min(max(map.logodds(y_occ,x_occ) + L_OCC, L_MIN), L_MAX);
                end
            end
        end
    end
end

function img = displayMap(map, P_FREE_TH, P_OCC_TH)
    p = 1 ./ (1 + exp(-map.logodds));
    img = 0.5 * ones(size(p));
    img(p <= P_FREE_TH) = 1.0;
    img(p >= P_OCC_TH)  = 0.0;
end

function tf = inBounds(map, x, y)
    tf = x>=1 && x<=map.W && y>=1 && y<=map.H;
end

function pose = clampPoseToMap(pose, map)
    epsMargin = 1e-3;

    if isfield(map, 'size_m')
        width_m  = map.size_m(1);
        height_m = map.size_m(2);
    elseif isfield(map, 'W') && isfield(map, 'H') && isfield(map, 'res')
        width_m  = map.W / map.res;
        height_m = map.H / map.res;
    else
        pose(3) = wrapToPiLocal(pose(3));
        return
    end

    xmin = map.origin(1) + epsMargin;
    xmax = map.origin(1) + width_m  - epsMargin;
    ymin = map.origin(2) + epsMargin;
    ymax = map.origin(2) + height_m - epsMargin;

    pose(1) = min(max(pose(1), xmin), xmax);
    pose(2) = min(max(pose(2), ymin), ymax);
    pose(3) = wrapToPiLocal(pose(3));
end

function cellXY = worldToCell(map, xy)
    c = (xy - map.origin) * map.res;
    x = floor(c(1)) + 1;
    y = floor(c(2)) + 1;

    if x < 1 || x > map.W || y < 1 || y > map.H
        cellXY = [nan nan];
    else
        cellXY = [x y];
    end
end

function cells = bresenham(x1,y1,x2,y2)
    dx = abs(x2-x1);
    dy = abs(y2-y1);
    sx = sign(x2-x1);
    sy = sign(y2-y1);

    x = x1; y = y1;
    cells = [x y];

    if dx > dy
        err = dx/2;
        while x ~= x2
            x = x + sx;
            err = err - dy;
            if err < 0
                y = y + sy;
                err = err + dx;
            end
            cells(end+1,:) = [x y]; 
        end
    else
        err = dy/2;
        while y ~= y2
            y = y + sy;
            err = err - dx;
            if err < 0
                x = x + sx;
                err = err + dy;
            end
            cells(end+1,:) = [x y];
        end
    end
end

function a = wrapToPiLocal(a)
    a = mod(a + pi, 2*pi) - pi;
end

function [cmd_F, cmd_L, cmd_R, cmd_S, turn_mode, turn_cycles, forward_cycles] = ...
    decideCommandFromScanStateful(rangesN, turn_mode, turn_cycles, forward_cycles, ...
                                  MIN_TURN_CYCLES, MIN_FWD_CYCLES)

    min_valid         = 0.05;
    front_block_th    = 0.70;
    front_clear_th    = 0.90;
    front_continue_th = 0.60;
    side_margin       = 0.12;

    cmd_F = 0; cmd_L = 0; cmd_R = 0; cmd_S = 0;

    r = rangesN;
    r(~isfinite(r)) = 2.0;
    r = max(r, min_valid);

    n = numel(r);
    mid = ceil(n/2);

    idxFront = max(1,mid-1):min(n,mid+1);


    idxRF = max(1,mid-5):max(1,mid-2);   % front-right
    idxLF = min(n,mid+2):min(n,mid+5);   % front-left

    idxRightSide = 1:max(1,mid-6);
    idxLeftSide  = min(n,mid+6):n;

    front      = min(r(idxFront));
    rightFront = min(r(idxRF));
    leftFront  = min(r(idxLF));

    rightSide = robustSideScore(r(idxRightSide));
    leftSide  = robustSideScore(r(idxLeftSide));

    fprintf('\n--- DEBUG SENSORI ---\n');
    fprintf('front=%.2f | leftSide=%.2f | rightSide=%.2f\n', front, leftSide, rightSide);
    fprintf('leftFront=%.2f | rightFront=%.2f\n', leftFront, rightFront);

    % score di svolta: conta di più il lato puro rispetto al frontale
    leftScore  = 0.55*leftSide  + 0.45*leftFront;
    rightScore = 0.55*rightSide + 0.45*rightFront;

    fprintf('leftScore=%.2f | rightScore=%.2f\n', leftScore, rightScore);
    % se davanti non è davvero bloccato, preferisci andare avanti
    if front >= front_block_th + 0.10
        cmd_F = 1;
        turn_mode = 0;
        turn_cycles = 0;
        forward_cycles = max(1, forward_cycles+1);
        return
    end

  
    if turn_mode ~= 0
        turn_cycles = turn_cycles + 1;
        forward_cycles = 0;

        if turn_cycles < MIN_TURN_CYCLES
            if turn_mode > 0
                cmd_L = 1;
            else
                cmd_R = 1;
            end
            return
        end

        if front >= front_clear_th
            turn_mode = 0;
            turn_cycles = 0;
            forward_cycles = 1;
            cmd_F = 1;
            return
        else
            if turn_mode > 0
                cmd_L = 1;
            else
                cmd_R = 1;
            end
            return
        end
    end

  
    if forward_cycles > 0
        if (forward_cycles < MIN_FWD_CYCLES) && (front >= front_block_th)
            forward_cycles = forward_cycles + 1;
            cmd_F = 1;
            return
        end
    end

    % avanti sicuro
    if front >= front_clear_th
        cmd_F = 1;
        turn_mode = 0;
        turn_cycles = 0;
        forward_cycles = max(1, forward_cycles+1);
        return
    end

    % bias in avanti
    bestSide = max(leftScore, rightScore);
    if front >= front_continue_th && front >= 0.75*bestSide
        cmd_F = 1;
        turn_mode = 0;
        turn_cycles = 0;
        forward_cycles = max(1, forward_cycles+1);
        return
    end

 
    forward_cycles = 0;

    if leftScore > rightScore + side_margin
        turn_mode = +1;
        turn_cycles = 1;
        cmd_L = 1;
    elseif rightScore > leftScore + side_margin
        turn_mode = -1;
        turn_cycles = 1;
        cmd_R = 1;
    else
        % se i lati sono quasi uguali, meglio avanti se possibile
        if front >= front_block_th
            cmd_F = 1;
            turn_mode = 0;
            turn_cycles = 0;
            forward_cycles = max(1, forward_cycles+1);
        else
            turn_mode = +1;
            turn_cycles = 1;
            cmd_L = 1;
        end
    end
end

function s = robustSideScore(vals)
    vals = vals(isfinite(vals));

    if isempty(vals)
        s = 0;
        return
    end

    vals = sort(vals, 'descend');
    k = min(2, numel(vals));
    s = mean(vals(1:k));
end

function s = commandToString(cmd_F, cmd_L, cmd_R, cmd_S)
    if cmd_F > 0.5
        s = 'F';
    elseif cmd_L > 0.5
        s = 'L';
    elseif cmd_R > 0.5
        s = 'R';
    elseif cmd_S > 0.5
        s = 'S';
    else
        s = 'NONE';
    end
end


function m = minFiniteOrInf(v)
    v = v(isfinite(v));

    if isempty(v)
        m = inf;
    else
        m = min(v);
    end
end



function localModel = buildLocalReferenceModel(map, pose_center, radius_m, P_FREE_TH, P_OCC_TH)

    p = 1 ./ (1 + exp(-map.logodds));

    cx = pose_center(1);
    cy = pose_center(2);

    epsB = 1e-6;

    xmin = max(map.origin(1) + epsB, cx - radius_m);
    xmax = min(map.origin(1) + map.size_m(1) - epsB, cx + radius_m);
    ymin = max(map.origin(2) + epsB, cy - radius_m);
    ymax = min(map.origin(2) + map.size_m(2) - epsB, cy + radius_m);

    cmin = worldToCell(map, [xmin ymin]);
    cmax = worldToCell(map, [xmax ymax]);

    if any(isnan(cmin)) || any(isnan(cmax))
        localModel = [];
        return
    end

    x1 = min(cmin(1), cmax(1));
    x2 = max(cmin(1), cmax(1));
    y1 = min(cmin(2), cmax(2));
    y2 = max(cmin(2), cmax(2));

    if x2 < x1 || y2 < y1
        localModel = [];
        return
    end

    pLocal = p(y1:y2, x1:x2);

    occ  = pLocal >= P_OCC_TH;
    free = pLocal <= P_FREE_TH;

    if nnz(occ) < 5
        distOcc = inf(size(occ));
    else
        distOcc = bwdist(occ) / map.res;
    end

    if nnz(free) < 5
        distFree = inf(size(free));
    else
        distFree = bwdist(free) / map.res;
    end

    localModel.distOcc  = distOcc;
    localModel.distFree = distFree;
    localModel.occMask  = occ;
    localModel.freeMask = free;
    localModel.nOcc     = nnz(occ);
    localModel.nFree    = nnz(free);

    localModel.x1 = x1;
    localModel.x2 = x2;
    localModel.y1 = y1;
    localModel.y2 = y2;

    localModel.origin = map.origin + [(x1-1)/map.res, (y1-1)/map.res];
    localModel.res    = map.res;
    localModel.W      = x2 - x1 + 1;
    localModel.H      = y2 - y1 + 1;
end

function refModel = buildReferenceModelHybrid(map, P_FREE_TH, P_OCC_TH)
    p = 1 ./ (1 + exp(-map.logodds));

    occ  = p >= P_OCC_TH;
    free = p <= P_FREE_TH;

    if nnz(occ) < 20
        distOcc = inf(size(occ));
    else
        distOcc = bwdist(occ) / map.res;
    end

    if nnz(free) < 20
        distFree = inf(size(free));
    else
        distFree = bwdist(free) / map.res;
    end

    refModel.distOcc  = distOcc;
    refModel.distFree = distFree;
    refModel.occMask  = occ;
    refModel.freeMask = free;
    refModel.nOcc     = nnz(occ);
    refModel.nFree    = nnz(free);
end

function [beamWeights, nFeatureBeams, structureScore] = computeBeamWeights(ranges, RANGE_MAX)
    n = numel(ranges);
    beamWeights = ones(1,n);

    r = ranges;
    r(~isfinite(r)) = RANGE_MAX;

    feat = zeros(1,n);

    for i = 2:n-1
        g = abs(r(i+1) - r(i-1));
        c = abs(r(i+1) - 2*r(i) + r(i-1));

        gradScore = min(g / 0.18, 1.0);
        curvScore = min(c / 0.12, 1.0);

        nearScore = 0;
        if r(i) < RANGE_MAX - 0.05
            nearScore = 1 - min(r(i)/RANGE_MAX, 1.0);
        end

        feat(i) = 0.95*gradScore + 0.75*curvScore + 0.35*nearScore;
    end

    beamWeights = 0.7 + feat;

    for i = 1:n
        if r(i) >= RANGE_MAX - 0.05
            beamWeights(i) = max(0.55, 0.8*beamWeights(i));
        end
    end

    beamWeights = beamWeights / max(mean(beamWeights), 1e-6);

    nFeatureBeams = nnz(feat > 0.45);
    structureScore = mean(feat);
end

function score = scorePoseHybrid(refModel, map, pose, scanAnglesRad, ranges, beamWeights, RANGE_MAX)

    totalCost = 0;
    totalW    = 0;
    usedBeams = 0;

    for i = 1:length(ranges)
        r = ranges(i);

        if ~isfinite(r) || r <= 0.08
            continue
        end

        th = pose(3) + scanAnglesRad(i);
        wi = beamWeights(i);

        if r < RANGE_MAX - 0.05
            dOcc = sampleDistMap(refModel.distOcc, map, pose, th, r);

            dFreeA = sampleDistMap(refModel.distFree, map, pose, th, 0.35*r);
            dFreeB = sampleDistMap(refModel.distFree, map, pose, th, 0.70*r);

            if ~isfinite(dOcc)
                continue
            end

            dOcc = min(dOcc, 0.35);

            freeTerms = [];
            if isfinite(dFreeA), freeTerms(end+1) = min(dFreeA,0.35); end
            if isfinite(dFreeB), freeTerms(end+1) = min(dFreeB,0.35); end 

            if isempty(freeTerms)
                freeCost = 0.20;
            else
                freeCost = mean(freeTerms);
            end

            beamCost = 1.20*dOcc + 0.35*freeCost;

        else
            rEff = RANGE_MAX - 0.10;

            dFreeA = sampleDistMap(refModel.distFree, map, pose, th, 0.40*rEff);
            dFreeB = sampleDistMap(refModel.distFree, map, pose, th, 0.85*rEff);

            freeTerms = [];
            if isfinite(dFreeA), freeTerms(end+1) = min(dFreeA,0.35); end 
            if isfinite(dFreeB), freeTerms(end+1) = min(dFreeB,0.35); end 

            if isempty(freeTerms)
                continue
            end

            beamCost = 0.70 * mean(freeTerms);
        end

        totalCost = totalCost + wi * beamCost;
        totalW    = totalW + wi;
        usedBeams = usedBeams + 1;
    end

    if usedBeams < 4 || totalW < 1e-6
        score = 1e3;
        return
    end

    score = totalCost / totalW;
end

function cellXY = worldToCellLocal(localModel, xy)
    c = (xy - localModel.origin) * localModel.res;
    x = floor(c(1)) + 1;
    y = floor(c(2)) + 1;

    if x < 1 || x > localModel.W || y < 1 || y > localModel.H
        cellXY = [nan nan];
    else
        cellXY = [x y];
    end
end

function d = sampleDistMap(distMap, mapStruct, pose, th, r)
    x = pose(1) + r*cos(th);
    y = pose(2) + r*sin(th);

    if isfield(mapStruct, 'W') && isfield(mapStruct, 'H') && isfield(mapStruct, 'origin') ...
            && isfield(mapStruct, 'res') && ~isfield(mapStruct, 'logodds')
        c = worldToCellLocal(mapStruct, [x y]);
    else
        c = worldToCell(mapStruct, [x y]);
    end

    if any(isnan(c))
        d = inf;
        return
    end

    d = distMap(c(2), c(1));
end

function [rx, ry, hx, hy] = poseToPlotData(pose, map)
    rx = (pose(1)-map.origin(1))*map.res;
    ry = (pose(2)-map.origin(2))*map.res;

    head_len = 0.25;
    hxw = pose(1) + head_len*cos(pose(3));
    hyw = pose(2) + head_len*sin(pose(3));

    hx = (hxw-map.origin(1))*map.res;
    hy = (hyw-map.origin(2))*map.res;
end

function pose_new = integratePose(pose, dx_b, dy_b, dth)
    th = pose(3);
    c = cos(th);
    s = sin(th);

    dx_w = c*dx_b - s*dy_b;
    dy_w = s*dx_b + c*dy_b;

    pose_new = pose;
    pose_new(1) = pose(1) + dx_w;
    pose_new(2) = pose(2) + dy_w;
    pose_new(3) = wrapToPiLocal(pose(3) + dth);
end

function [pose_best, bestScore, baseScore, scoreGap] = localPoseSearchHybridGap( ...
    refModel, map, pose_center, scanAnglesRad, ranges, beamWeights, ...
    SEARCH_DFWD, SEARCH_DLAT, SEARCH_DTH, RANGE_MAX, ...
    LAMBDA_POS, LAMBDA_ANG)

    pose_best = pose_center;
    baseScore = scorePoseHybrid(refModel, map, pose_center, scanAnglesRad, ranges, beamWeights, RANGE_MAX);
    bestScore = baseScore;
    bestCost  = baseScore;
    secondBestCost = inf;

    for dth = SEARCH_DTH
        th = wrapToPiLocal(pose_center(3) + dth);
        ct = cos(th);
        st = sin(th);

        for dfwd = SEARCH_DFWD
            for dlat = SEARCH_DLAT
                cand = pose_center;

                dx_w = ct*dfwd - st*dlat;
                dy_w = st*dfwd + ct*dlat;

                cand(1) = cand(1) + dx_w;
                cand(2) = cand(2) + dy_w;
                cand(3) = th;

                cand = clampPoseToMap(cand, map);

                rawScore = scorePoseHybrid(refModel, map, cand, scanAnglesRad, ranges, beamWeights, RANGE_MAX);

                regCost = LAMBDA_POS*hypot(dfwd, dlat) + LAMBDA_ANG*abs(dth);
                totalCost = rawScore + regCost;

                if totalCost < bestCost - 1e-9
                    secondBestCost = bestCost;
                    bestCost  = totalCost;
                    bestScore = rawScore;
                    pose_best = cand;
                elseif totalCost < secondBestCost - 1e-9
                    secondBestCost = totalCost;
                end
            end
        end
    end

    if isfinite(secondBestCost) && isfinite(bestCost)
        scoreGap = secondBestCost - bestCost;
    else
        scoreGap = 0;
    end
end

function [candidatePoses, yawScores] = generatePoseCandidatesYawThenShift( ...
    refModel, pose_pred, scanAnglesRad, ranges, beamWeights, ...
    RANGE_MAX, SEARCH_YAW_ONLY, TOPK_YAW, MAX_TRANSL_FROM_VOTES, MIN_VOTE_BEAMS)

    yawScoresAll = inf(1, numel(SEARCH_YAW_ONLY));

    for i = 1:numel(SEARCH_YAW_ONLY)
        dth = SEARCH_YAW_ONLY(i);

        pose_yaw = pose_pred;
        pose_yaw(3) = wrapToPiLocal(pose_pred(3) + dth);

        yawScoresAll(i) = scorePoseYawOnly( ...
            refModel, pose_yaw, scanAnglesRad, ranges, beamWeights, RANGE_MAX);
    end

    [sortedScores, idxSort] = sort(yawScoresAll, 'ascend');
    keepK = min(TOPK_YAW, numel(idxSort));

    candidatePoses = [];
    yawScores = [];

    for j = 1:keepK
        idx = idxSort(j);

        pose_yaw = pose_pred;
        pose_yaw(3) = wrapToPiLocal(pose_pred(3) + SEARCH_YAW_ONLY(idx));

        candidatePoses(:,end+1) = pose_yaw;
        yawScores(end+1) = sortedScores(j); 
    end

    if isempty(candidatePoses)
        candidatePoses = pose_pred;
        yawScores = inf;
    end
end

function score = scorePoseYawOnly(refModel, pose, scanAnglesRad, ranges, beamWeights, RANGE_MAX)
    score = scorePoseHybrid(refModel, refModel, pose, scanAnglesRad, ranges, beamWeights, RANGE_MAX);
end




function pose_out = fusePoseCorridorAware(pose_pred, pose_match, alpha_lat, alpha_ang)
    dpos_w = pose_match(1:2) - pose_pred(1:2);

    ct = cos(pose_pred(3));
    st = sin(pose_pred(3));

    dx_body =  ct*dpos_w(1) + st*dpos_w(2);
    dy_body = -st*dpos_w(1) + ct*dpos_w(2);

    dx_body_f = 0.15 * dx_body;
    dy_body_f = alpha_lat * dy_body;

    dx_w =  ct*dx_body_f - st*dy_body_f;
    dy_w =  st*dx_body_f + ct*dy_body_f;

    pose_out = pose_pred;
    pose_out(1) = pose_pred(1) + dx_w;
    pose_out(2) = pose_pred(2) + dy_w;
    pose_out(3) = angleLerp(pose_pred(3), pose_match(3), alpha_ang);
end

function ang = angleLerp(a, b, alpha)
    d = wrapToPiLocal(b - a);
    ang = wrapToPiLocal(a + alpha * d);
end

function sendRobotMoveCommand(t, cmdChar)
    switch upper(cmdChar)
        case 'F'
            cmdByte = uint8(80);
        case 'L'
            cmdByte = uint8(88);
        case 'R'
            cmdByte = uint8(90);
        case 'S'
            return
        otherwise
            error('Comando non valido: %s', cmdChar);
    end

    pkt = uint8([128, cmdByte, 129]);
    write(t, pkt);

    waitRobotOrderDone(t, 25);
end

function sendActiveModeCommand(t)
    pkt = uint8([128, 92, 129]);
    write(t, pkt);
    waitRobotOrderDone(t, 25);
end

function scan = requestValidScan(t, nRays, rangeMinM, rangeMaxM)
    write(t, uint8([128, 40, 129]));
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

    % conversione in metri
    rangesM = rangesMM / 1000.0;

    fprintf('rangesM raw = ');
    disp(rangesM)

    noHitMask    = (rangesMM >= 9000);
    tooCloseMask = (rangesM < rangeMinM);
    tooFarMask   = (rangesM > rangeMaxM) & ~noHitMask;

    fprintf('noHitMask = ');
    disp(noHitMask)

    fprintf('tooCloseMask = ');
    disp(tooCloseMask)

    fprintf('tooFarMask = ');
    disp(tooFarMask)

    % 9999 vuol dire libero fino al massimo range
    rangesM(noHitMask) = rangeMaxM;

    % misure davvero non valide
    rangesM(tooCloseMask | tooFarMask) = NaN;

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