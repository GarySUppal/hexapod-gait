# MATLAB Hexapod Simulation

## Gait Workbench with Dynamics & Stability Analysis

```matlab
% hexapod_baseline_workbench.m
% BASELINE HEXAPOD GAIT WORKBENCH (clean + feasible)
% + DYNAMICS ANALYSIS (velocity, acceleration)
% + STABILITY ANALYSIS (support polygon, stability margin)
%
% Purpose:
%   - Generate a simple tripod gait that stays within servo limits
%   - Quantify whether any commanded foot points are outside kinematic reach
%   - Compute joint velocities and accelerations for given gait period T
%   - Compute stability margin throughout gait cycle
%   - Sweep STEP_LENGTH and STEP_HEIGHT to find good parameters

clear; clc; close all;

%% ===================== USER SETTINGS =====================

% Geometry (mm)
L_COXA  = 60.0;
L_FEMUR = 45.5;
L_TIBIA = 120.68;

% Rest pose
REST_R = 140.0;          % radial from body center (your REST_Y_MAG)
REST_Z = -65.0;          % body height below coxa pivot

% Baseline gait parameters
P.stepLen    = 40.0;     % mm
P.stepHt     = 30.0;     % mm
P.stanceFrac = 0.75;     % 0.70-0.80 typical
P.liftSign   = -1.0;     % -1 means lift (more negative Z during swing)
P.amp        = 1.0;

% Servo safety window
P.servoMin = 5.0;
P.servoMax = 175.0;

% Servo velocity/accel limits (MG90S typical)
SERVO_MAX_VEL = 300;     % deg/s (no load ~0.1s/60deg = 600 deg/s, use 50% margin)
SERVO_MAX_ACC = 2000;    % deg/s^2 (estimate)

% Gait period candidates to analyze (seconds)
T_candidates = [2.0, 2.5, 3.0, 3.5, 4.0];

% Simulation resolution
N = 400;
phase = linspace(0, 1, N);
dPhi = 1 / (N-1);  % phase step

% Sweeps
DO_STEP_SWEEP = false;
stepLenList = 20:5:80;
stepHtList  = 10:5:70;

DO_Z_SWEEP = false;
restZList = -25:-5:-90;

% NEW: Speed optimization sweep
DO_SPEED_SWEEP = true;
speedSweep.stepLenList = 60:10:100;     % mm
speedSweep.stepHtList  = 10:5:30;       % mm
speedSweep.restZList   = -55:-5:-70;    % mm (constrained to safe range)
speedSweep.periodList  = 1.5:0.25:3.0;  % seconds
speedSweep.velLimit    = 300;           % deg/s
speedSweep.accLimit    = 3000;          % deg/s^2

% Detailed validation of specific config
DO_DETAILED_VALIDATION = true;
validationConfig.stepLen = 80;
validationConfig.stepHt = 15;
validationConfig.restZ = -65;
validationConfig.period = 2.0;

%% ===================== LEG DEFINITIONS =====================

legs = struct( ...
  'name',  {"LF","LM","LR","RF","RM","RR"}, ...
  'mount', {-30, -90, -150,  30,  90, 150}, ...
  'phase', {0.0, 0.5, 0.0,  0.5, 0.0, 0.5} ...
);
nLeg = numel(legs);

% Precompute rest XY per leg and neutral IK
for i = 1:nLeg
    M = legs(i).mount;
    legs(i).restX = REST_R * cosd(M);
    legs(i).restY = REST_R * sind(M);
    [legs(i).a0, legs(i).f0, legs(i).t0] = ik_teensy(REST_R, 0.0, REST_Z, L_COXA, L_FEMUR, L_TIBIA);
end

%% ===================== BASELINE RUN =====================

sim = simulate_cycle(phase, legs, P, REST_R, REST_Z, L_COXA, L_FEMUR, L_TIBIA);

print_diag("BASELINE", legs, sim);
plot_results(phase, legs, sim, REST_Z, P);

%% ===================== DYNAMICS ANALYSIS =====================

fprintf('\n=== DYNAMICS ANALYSIS ===\n');

% Compute dθ/dφ and d²θ/dφ² using circular differences
[dTheta_dPhi, d2Theta_dPhi2] = compute_derivatives(sim.servo, dPhi);

% Store for plotting
dynamics.dTheta_dPhi = dTheta_dPhi;
dynamics.d2Theta_dPhi2 = d2Theta_dPhi2;

% Analyze for each gait period T
fprintf('\nGait Period Analysis:\n');
fprintf('%-6s | %-12s | %-12s | %-12s | %-12s\n', 'T(s)', 'MaxVel(d/s)', 'MaxAcc(d/s2)', 'VelOK?', 'AccOK?');
fprintf('%s\n', repmat('-', 1, 70));

dynamics.T_results = struct();
for idx = 1:numel(T_candidates)
    T = T_candidates(idx);
    
    % Convert to actual velocity and acceleration
    % θ̇ = (dθ/dφ) * (dφ/dt) = (dθ/dφ) * (1/T)
    % θ̈ = (d²θ/dφ²) * (1/T²)
    theta_dot = dTheta_dPhi / T;           % deg/s
    theta_ddot = d2Theta_dPhi2 / (T^2);    % deg/s²
    
    maxVel = max(abs(theta_dot(:)));
    maxAcc = max(abs(theta_ddot(:)));
    
    velOK = maxVel <= SERVO_MAX_VEL;
    accOK = maxAcc <= SERVO_MAX_ACC;
    
    fprintf('%-6.1f | %-12.1f | %-12.1f | %-12s | %-12s\n', ...
        T, maxVel, maxAcc, yesno(velOK), yesno(accOK));
    
    dynamics.T_results(idx).T = T;
    dynamics.T_results(idx).maxVel = maxVel;
    dynamics.T_results(idx).maxAcc = maxAcc;
    dynamics.T_results(idx).theta_dot = theta_dot;
    dynamics.T_results(idx).theta_ddot = theta_ddot;
end

% Plot velocity/acceleration profiles for middle T
T_plot = T_candidates(ceil(numel(T_candidates)/2));
plot_dynamics(phase, dynamics, T_plot, legs, SERVO_MAX_VEL, SERVO_MAX_ACC);

%% ===================== STABILITY ANALYSIS =====================

fprintf('\n=== STABILITY ANALYSIS ===\n');

% Compute stability margin for each phase
% COM assumed at (0, 0) in body frame
COM = [0, 0];
stability = compute_stability(phase, legs, sim, P, COM);

fprintf('Min stability margin: %.1f mm at phase %.3f\n', ...
    stability.minMargin, stability.minMarginPhase);
fprintf('Mean stability margin: %.1f mm\n', mean(stability.margin));

% Phases with negative margin (unstable)
unstable_phases = phase(stability.margin < 0);
if isempty(unstable_phases)
    fprintf('All phases stable (margin > 0)\n');
else
    fprintf('WARNING: %d unstable phases detected!\n', numel(unstable_phases));
end

plot_stability(phase, stability, legs, sim, P, REST_Z);

%% ===================== STEP SWEEP =====================

if DO_STEP_SWEEP
    [best, sweep] = sweep_step_params(phase, legs, P, REST_R, REST_Z, ...
        L_COXA, L_FEMUR, L_TIBIA, stepLenList, stepHtList);

    fprintf('\nSWEEP BEST: stepLen=%.1f stepHt=%.1f proj=%d viol=%d\n', ...
        best.stepLen, best.stepHt, best.projTot, best.violTot);

    figure('Name','Feasible Region');
    imagesc(stepLenList, stepHtList, sweep.feasible);
    axis xy; grid on;
    xlabel('STEP_LENGTH (mm)'); ylabel('STEP_HEIGHT (mm)');
    title(sprintf('Feasible (servo in [%.0f..%.0f])', P.servoMin, P.servoMax));
    colorbar;
end

%% ===================== REST_Z SWEEP =====================

if DO_Z_SWEEP
    bestAll = struct('REST_Z',nan,'stepLen',nan,'stepHt',nan,'projTot',inf,'violTot',inf);
    fprintf('\n=== REST_Z SWEEP ===\n');
    for rz = restZList
        legs2 = legs;
        for i = 1:nLeg
            [legs2(i).a0, legs2(i).f0, legs2(i).t0] = ik_teensy(REST_R, 0.0, rz, L_COXA, L_FEMUR, L_TIBIA);
            legs2(i).restX = REST_R*cosd(legs2(i).mount);
            legs2(i).restY = REST_R*sind(legs2(i).mount);
        end

        [best, ~] = sweep_step_params(phase, legs2, P, REST_R, rz, ...
            L_COXA, L_FEMUR, L_TIBIA, stepLenList, stepHtList);

        fprintf('REST_Z=%6.1f | bestLen=%5.1f bestHt=%5.1f | proj=%d viol=%d\n', ...
            rz, best.stepLen, best.stepHt, best.projTot, best.violTot);

        if best.violTot == 0
            better = (best.projTot < bestAll.projTot) || ...
                     (best.projTot == bestAll.projTot && best.stepLen > bestAll.stepLen);
            if better
                bestAll.REST_Z = rz;
                bestAll.stepLen = best.stepLen;
                bestAll.stepHt = best.stepHt;
                bestAll.projTot = best.projTot;
                bestAll.violTot = best.violTot;
            end
        end
    end
    fprintf('\nBEST OVERALL: REST_Z=%.1f stepLen=%.1f stepHt=%.1f\n', ...
        bestAll.REST_Z, bestAll.stepLen, bestAll.stepHt);
end

fprintf('\n=== ANALYSIS COMPLETE ===\n');

%% ===================== SPEED OPTIMIZATION SWEEP =====================

if DO_SPEED_SWEEP
    fprintf('\n=== SPEED OPTIMIZATION SWEEP ===\n');
    fprintf('Finding fastest servo-safe configuration...\n\n');
    
    results = [];
    idx = 0;
    
    for rZ = speedSweep.restZList
        % Update neutral IK for this REST_Z
        legs_temp = legs;
        for i = 1:nLeg
            [legs_temp(i).a0, legs_temp(i).f0, legs_temp(i).t0] = ik_teensy(REST_R, 0.0, rZ, L_COXA, L_FEMUR, L_TIBIA);
        end
        
        for sLen = speedSweep.stepLenList
            for sHt = speedSweep.stepHtList
                for T = speedSweep.periodList
                    idx = idx + 1;
                    
                    % Update parameters
                    P2 = P;
                    P2.stepLen = sLen;
                    P2.stepHt = sHt;
                    
                    % Simulate
                    sim2 = simulate_cycle(phase, legs_temp, P2, REST_R, rZ, L_COXA, L_FEMUR, L_TIBIA);
                    
                    % Check servo position limits
                    violCount = sum(sim2.viol(:));
                    projCount = sum(sim2.proj(:));
                    
                    % Compute dynamics
                    [dTheta, d2Theta] = compute_derivatives(sim2.servo, dPhi);
                    theta_dot = dTheta / T;
                    theta_ddot = d2Theta / (T^2);
                    maxVel = max(abs(theta_dot(:)));
                    maxAcc = max(abs(theta_ddot(:)));
                    
                    % Compute stability
                    stab = compute_stability(phase, legs_temp, sim2, P2, [0,0]);
                    minMargin = stab.minMargin;
                    
                    % Walking speed (mm/s)
                    walkSpeed = sLen / T;
                    
                    % Check feasibility
                    velOK = maxVel <= speedSweep.velLimit;
                    accOK = maxAcc <= speedSweep.accLimit;
                    posOK = (violCount == 0) && (projCount == 0);
                    stabOK = minMargin > 20;
                    
                    feasible = velOK && posOK && stabOK;
                    
                    % Store result
                    results(idx).restZ = rZ;
                    results(idx).stepLen = sLen;
                    results(idx).stepHt = sHt;
                    results(idx).period = T;
                    results(idx).walkSpeed = walkSpeed;
                    results(idx).maxVel = maxVel;
                    results(idx).maxAcc = maxAcc;
                    results(idx).minMargin = minMargin;
                    results(idx).feasible = feasible;
                    results(idx).velOK = velOK;
                    results(idx).accOK = accOK;
                    results(idx).posOK = posOK;
                    results(idx).stabOK = stabOK;
                end
            end
        end
    end
    
    % Find feasible configurations
    feasibleIdx = find([results.feasible]);
    
    if ~isempty(feasibleIdx)
        % Sort by walking speed (descending)
        feasibleResults = results(feasibleIdx);
        [~, sortIdx] = sort([feasibleResults.walkSpeed], 'descend');
        sortedResults = feasibleResults(sortIdx);
        
        % Display top 10
        fprintf('Top 10 fastest feasible configurations:\n');
        fprintf('%-7s | %-6s | %-5s | %-5s | %-10s | %-8s | %-8s | %-6s\n', ...
            'REST_Z', 'StpLen', 'StpHt', 'T(s)', 'Speed(mm/s)', 'MaxVel', 'MaxAcc', 'Margin');
        fprintf('%s\n', repmat('-', 1, 80));
        
        for i = 1:min(10, numel(sortedResults))
            r = sortedResults(i);
            fprintf('%-7.0f | %-6.0f | %-5.0f | %-5.2f | %-10.1f | %-8.1f | %-8.0f | %-6.1f\n', ...
                r.restZ, r.stepLen, r.stepHt, r.period, r.walkSpeed, r.maxVel, r.maxAcc, r.minMargin);
        end
        
        % Best configuration
        best = sortedResults(1);
        fprintf('\n=== OPTIMAL CONFIGURATION ===\n');
        fprintf('REST_Z = %.1f mm\n', best.restZ);
        fprintf('STEP_LENGTH = %.1f mm\n', best.stepLen);
        fprintf('STEP_HEIGHT = %.1f mm\n', best.stepHt);
        fprintf('GAIT_PERIOD = %.2f s (%d ms)\n', best.period, round(best.period*1000));
        fprintf('Walking speed = %.1f mm/s (%.1f mm/min)\n', best.walkSpeed, best.walkSpeed*60);
        fprintf('Max servo velocity = %.1f deg/s\n', best.maxVel);
        fprintf('Max servo acceleration = %.0f deg/s²\n', best.maxAcc);
        fprintf('Min stability margin = %.1f mm\n', best.minMargin);
    end
end

%% ===================== DETAILED VALIDATION =====================

if DO_DETAILED_VALIDATION
    fprintf('\n=== DETAILED VALIDATION ===\n');
    fprintf('Config: REST_Z=%.0f, L=%.0f, H=%.0f, T=%.2fs\n', ...
        validationConfig.restZ, validationConfig.stepLen, ...
        validationConfig.stepHt, validationConfig.period);
    
    % Update legs for this REST_Z
    legs_val = legs;
    rZ_val = validationConfig.restZ;
    for i = 1:nLeg
        [legs_val(i).a0, legs_val(i).f0, legs_val(i).t0] = ik_teensy(REST_R, 0.0, rZ_val, L_COXA, L_FEMUR, L_TIBIA);
    end
    
    % Update parameters
    P_val = P;
    P_val.stepLen = validationConfig.stepLen;
    P_val.stepHt = validationConfig.stepHt;
    T_val = validationConfig.period;
    
    % Simulate
    sim_val = simulate_cycle(phase, legs_val, P_val, REST_R, rZ_val, L_COXA, L_FEMUR, L_TIBIA);
    
    % Compute dynamics
    [dTheta_val, d2Theta_val] = compute_derivatives(sim_val.servo, dPhi);
    theta_dot_val = dTheta_val / T_val;
    theta_ddot_val = d2Theta_val / (T_val^2);
    
    % Compute stability
    stab_val = compute_stability(phase, legs_val, sim_val, P_val, [0,0]);
    
    % Print diagnostics
    print_diag("VALIDATION", legs_val, sim_val);
    
    fprintf('\nDynamics at T=%.2fs:\n', T_val);
    fprintf('  Max velocity: %.1f deg/s (limit: %d)\n', max(abs(theta_dot_val(:))), SERVO_MAX_VEL);
    fprintf('  Max acceleration: %.0f deg/s² (limit: %d)\n', max(abs(theta_ddot_val(:))), SERVO_MAX_ACC);
    
    fprintf('\nStability:\n');
    fprintf('  Min margin: %.1f mm at phase %.3f\n', stab_val.minMargin, stab_val.minMarginPhase);
    fprintf('  Mean margin: %.1f mm\n', mean(stab_val.margin));
    
    % Walking metrics
    walkSpeed = validationConfig.stepLen / T_val;
    fprintf('\nWalking Performance:\n');
    fprintf('  Speed: %.1f mm/s (%.1f cm/s)\n', walkSpeed, walkSpeed/10);
    fprintf('  Speed: %.1f mm/min (%.1f m/min)\n', walkSpeed*60, walkSpeed*60/1000);
    fprintf('  Step frequency: %.2f Hz\n', 1/T_val);
    
    % Plot validation results
    figure('Name', 'Detailed Validation - Trajectories', 'Position', [100 100 1200 800]);
    
    % Foot paths in body frame (top view)
    subplot(2,3,1);
    hold on; grid on; axis equal;
    title('Foot Paths (Top View)');
    xlabel('X body (mm)'); ylabel('Y body (mm)');
    colors = lines(nLeg);
    for i = 1:nLeg
        Pp = squeeze(sim_val.footBody(:,:,i));
        plot(Pp(:,1), Pp(:,2), '-', 'Color', colors(i,:), 'LineWidth', 1.5);
        % Mark start
        plot(Pp(1,1), Pp(1,2), 'o', 'Color', colors(i,:), 'MarkerFaceColor', colors(i,:));
    end
    plot(0, 0, 'kx', 'MarkerSize', 15, 'LineWidth', 2);
    legend([{legs_val.name}, {'COM'}], 'Location', 'bestoutside');
    
    % Foot paths XZ (side view)
    subplot(2,3,2);
    hold on; grid on;
    title('Foot Paths (Side View - Leg Frame)');
    xlabel('X leg (mm)'); ylabel('Z leg (mm)');
    for i = 1:nLeg
        Pp = squeeze(sim_val.footLeg(:,:,i));
        plot(Pp(:,1), Pp(:,3), '-', 'Color', colors(i,:), 'LineWidth', 1.5);
    end
    yline(rZ_val, 'k--', 'REST\_Z');
    legend({legs_val.name}, 'Location', 'bestoutside');
    
    % Stability margin
    subplot(2,3,3);
    plot(phase, stab_val.margin, 'b-', 'LineWidth', 2);
    hold on; grid on;
    yline(0, 'r--', 'Unstable');
    yline(20, 'g--', 'Min Safe');
    xlabel('Phase'); ylabel('Stability Margin (mm)');
    title('Stability Margin vs Phase');
    [minM, minIdx] = min(stab_val.margin);
    plot(phase(minIdx), minM, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    
    % Joint velocities
    subplot(2,3,4);
    hold on; grid on;
    title(sprintf('Joint Velocities (T=%.2fs)', T_val));
    xlabel('Phase'); ylabel('Velocity (deg/s)');
    jointNames = {'Coxa', 'Femur', 'Tibia'};
    lineStyles = {'-', '--', ':'};
    for j = 1:3
        for i = 1:nLeg
            plot(phase, theta_dot_val(:,j,i), lineStyles{j}, 'Color', colors(i,:), 'LineWidth', 1);
        end
    end
    yline(SERVO_MAX_VEL, 'r-', 'LineWidth', 2);
    yline(-SERVO_MAX_VEL, 'r-', 'LineWidth', 2);
    
    % Joint accelerations
    subplot(2,3,5);
    hold on; grid on;
    title(sprintf('Joint Accelerations (T=%.2fs)', T_val));
    xlabel('Phase'); ylabel('Acceleration (deg/s²)');
    for j = 1:3
        for i = 1:nLeg
            plot(phase, theta_ddot_val(:,j,i), lineStyles{j}, 'Color', colors(i,:), 'LineWidth', 1);
        end
    end
    yline(SERVO_MAX_ACC, 'r-', 'LineWidth', 2);
    yline(-SERVO_MAX_ACC, 'r-', 'LineWidth', 2);
    
    % Support polygon at min margin
    subplot(2,3,6);
    hold on; grid on; axis equal;
    title(sprintf('Support Polygon at Min Margin (phase=%.3f)', stab_val.minMarginPhase));
    xlabel('X body (mm)'); ylabel('Y body (mm)');
    
    for i = 1:nLeg
        foot = sim_val.footBody(minIdx, :, i);
        if sim_val.inStance(minIdx, i)
            plot(foot(1), foot(2), 'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
        else
            plot(foot(1), foot(2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
        end
        text(foot(1)+5, foot(2)+5, legs_val(i).name, 'FontSize', 9);
    end
    
    hull = stab_val.support_poly{minIdx};
    if ~isempty(hull)
        hull_closed = [hull; hull(1,:)];
        fill(hull(:,1), hull(:,2), 'g', 'FaceAlpha', 0.2);
        plot(hull_closed(:,1), hull_closed(:,2), 'g-', 'LineWidth', 2);
    end
    plot(0, 0, 'kx', 'MarkerSize', 15, 'LineWidth', 3);
    text(5, 5, 'COM', 'FontWeight', 'bold');
end

%% ===================== CORE FUNCTIONS =====================

function sim = simulate_cycle(phase, legs, P, REST_R, REST_Z, Lc, Lf, Lt)
    N = numel(phase);
    nLeg = numel(legs);

    sim.footBody = nan(N,3,nLeg);
    sim.footLeg  = nan(N,3,nLeg);
    sim.servo    = nan(N,3,nLeg);
    sim.proj     = zeros(N,nLeg);
    sim.tooClose = zeros(N,nLeg);
    sim.tooFar   = zeros(N,nLeg);
    sim.viol     = zeros(N,nLeg);
    sim.Draw     = nan(N,nLeg);
    sim.Dmin     = abs(Lf - Lt) + 0.01;
    sim.Dmax     = (Lf + Lt) - 0.01;
    sim.inStance = false(N, nLeg);  % Track stance vs swing

    for i = 1:nLeg
        M = legs(i).mount;
        cosM = cosd(M); sinM = sind(M);
        isLeft = (M < 0);  % Left legs have negative mount angles

        for k = 1:N
            lp = normalizePhase(phase(k) + legs(i).phase);

            [stride, Z] = footPath_baseline(lp, P, REST_Z);

            % Track if in stance
            swingFrac = 1 - P.stanceFrac;
            sim.inStance(k, i) = (lp >= swingFrac);

            % Invert stride for left legs (coxa direction is opposite)
            if isLeft
                stride = -stride;
            end
            
            % Straight-line foot path: work in leg frame
            % footY_leg = stride (controls coxa sweep)
            % footX_leg adjusted to keep foot on straight line
            maxStride = REST_R * 0.9;
            stride = max(-maxStride, min(maxStride, stride));
            
            fxL = sqrt(REST_R^2 - stride^2);  % Compensate for straight line
            fyL = stride;
            fzL = Z;
            
            % Store leg frame position
            sim.footLeg(k,:,i) = [fxL fyL fzL];
            
            % Convert back to body frame for visualization
            fxB = fxL*cosM - fyL*sinM;
            fyB = fxL*sinM + fyL*cosM;
            fzB = fzL;
            sim.footBody(k,:,i) = [fxB fyB fzB];

            [fxLp, fyLp, fzLp, didProj, tooClose, tooFar, Draw] = clampReachProjected(fxL, fyL, fzL, Lc, Lf, Lt);
            sim.proj(k,i)     = didProj;
            sim.tooClose(k,i) = tooClose;
            sim.tooFar(k,i)   = tooFar;
            sim.Draw(k,i)     = Draw;

            [a,f,t] = ik_teensy(fxLp, fyLp, fzLp, Lc, Lf, Lt);

            coxa  = 90 + (a - legs(i).a0);
            femur = 90 + (f - legs(i).f0);
            tibia = 90 + (t - legs(i).t0);

            sim.servo(k,:,i) = [coxa femur tibia];

            if any(sim.servo(k,:,i) < P.servoMin) || any(sim.servo(k,:,i) > P.servoMax)
                sim.viol(k,i) = 1;
            end
        end
    end
end

function [dTheta, d2Theta] = compute_derivatives(servo, dPhi)
    % Compute circular derivatives of servo angles
    % servo is [N x 3 x nLeg]
    [N, nJoint, nLeg] = size(servo);
    
    dTheta = zeros(N, nJoint, nLeg);
    d2Theta = zeros(N, nJoint, nLeg);
    
    for leg = 1:nLeg
        for joint = 1:nJoint
            theta = servo(:, joint, leg);
            
            % Circular first derivative (central difference)
            for k = 1:N
                kp = mod(k, N) + 1;      % k+1 with wrap
                km = mod(k-2, N) + 1;    % k-1 with wrap
                dTheta(k, joint, leg) = (theta(kp) - theta(km)) / (2 * dPhi);
            end
            
            % Circular second derivative
            for k = 1:N
                kp = mod(k, N) + 1;
                km = mod(k-2, N) + 1;
                d2Theta(k, joint, leg) = (theta(kp) - 2*theta(k) + theta(km)) / (dPhi^2);
            end
        end
    end
end

function stability = compute_stability(phase, legs, sim, P, COM)
    N = numel(phase);
    nLeg = numel(legs);
    
    stability.margin = zeros(N, 1);
    stability.support_poly = cell(N, 1);
    stability.stance_feet = cell(N, 1);
    
    for k = 1:N
        % Find feet in stance
        stance_idx = find(sim.inStance(k, :));
        
        if numel(stance_idx) < 3
            % Less than 3 feet = unstable
            stability.margin(k) = -inf;
            stability.support_poly{k} = [];
            stability.stance_feet{k} = stance_idx;
            continue;
        end
        
        % Get foot positions in body XY plane
        feet_xy = zeros(numel(stance_idx), 2);
        for j = 1:numel(stance_idx)
            foot = sim.footBody(k, :, stance_idx(j));
            feet_xy(j, :) = [foot(1), foot(2)];
        end
        
        % Compute convex hull
        try
            K = convhull(feet_xy(:,1), feet_xy(:,2));
            hull_pts = feet_xy(K(1:end-1), :);  % Remove duplicate last point
        catch
            % Collinear points
            stability.margin(k) = 0;
            stability.support_poly{k} = feet_xy;
            stability.stance_feet{k} = stance_idx;
            continue;
        end
        
        stability.support_poly{k} = hull_pts;
        stability.stance_feet{k} = stance_idx;
        
        % Compute stability margin = min distance from COM to hull edges
        margin = point_to_polygon_distance(COM, hull_pts);
        stability.margin(k) = margin;
    end
    
    [stability.minMargin, minIdx] = min(stability.margin);
    stability.minMarginPhase = phase(minIdx);
end

function dist = point_to_polygon_distance(pt, poly)
    % Compute signed distance from point to polygon
    % Positive = inside, Negative = outside
    n = size(poly, 1);
    
    % Check if point is inside polygon
    inside = inpolygon(pt(1), pt(2), poly(:,1), poly(:,2));
    
    % Compute min distance to edges
    minDist = inf;
    for i = 1:n
        j = mod(i, n) + 1;
        p1 = poly(i, :);
        p2 = poly(j, :);
        d = point_to_segment_distance(pt, p1, p2);
        minDist = min(minDist, d);
    end
    
    if inside
        dist = minDist;
    else
        dist = -minDist;
    end
end

function d = point_to_segment_distance(pt, p1, p2)
    % Distance from point to line segment
    v = p2 - p1;
    w = pt - p1;
    
    c1 = dot(w, v);
    if c1 <= 0
        d = norm(pt - p1);
        return;
    end
    
    c2 = dot(v, v);
    if c2 <= c1
        d = norm(pt - p2);
        return;
    end
    
    b = c1 / c2;
    pb = p1 + b * v;
    d = norm(pt - pb);
end

function [best, sweep] = sweep_step_params(phase, legs, P, REST_R, REST_Z, Lc, Lf, Lt, stepLenList, stepHtList)
    feasible = false(numel(stepHtList), numel(stepLenList));
    projTot  = zeros(size(feasible));
    violTot  = zeros(size(feasible));

    best = struct('stepLen',nan,'stepHt',nan,'projTot',inf,'violTot',inf);

    for a = 1:numel(stepLenList)
        for b = 1:numel(stepHtList)
            P2 = P;
            P2.stepLen = stepLenList(a);
            P2.stepHt  = stepHtList(b);

            sim2 = simulate_cycle(phase, legs, P2, REST_R, REST_Z, Lc, Lf, Lt);

            v = sum(sim2.viol(:));
            p = sum(sim2.proj(:));

            violTot(b,a) = v;
            projTot(b,a) = p;
            feasible(b,a) = (v == 0);

            if v == 0
                better = (p < best.projTot) || ...
                         (p == best.projTot && stepLenList(a) > best.stepLen) || ...
                         (p == best.projTot && stepLenList(a) == best.stepLen && stepHtList(b) > best.stepHt);
                if better
                    best.stepLen = stepLenList(a);
                    best.stepHt  = stepHtList(b);
                    best.projTot = p;
                    best.violTot = v;
                end
            end
        end
    end

    sweep.feasible = feasible;
    sweep.projTot  = projTot;
    sweep.violTot  = violTot;
end

function [X,Z] = footPath_baseline(lp, P, REST_Z)
    swingFrac = 1 - P.stanceFrac;
    half = 0.5 * P.stepLen;

    if lp < swingFrac
        % Swing phase: use cosine bell for zero-slope at endpoints
        w = lp / swingFrac;  % 0..1
        % Cosine interpolation: zero derivative at w=0 and w=1
        u = 0.5 * (1 - cos(pi * w));
        X = -half + P.stepLen * u;
        
        % Smooth5 bell curve for Z: zero velocity at takeoff and landing
        bell = smooth5(w) * smooth5(1 - w) * 4.0;  % Peaks at 1.0 at midpoint
        Z = REST_Z + P.liftSign * P.stepHt * bell;
    else
        % Stance phase: cosine bell for zero-slope at endpoints
        w = (lp - swingFrac) / P.stanceFrac;  % 0..1
        u = 0.5 * (1 - cos(pi * w));
        X = +half - P.stepLen * u;
        Z = REST_Z;
    end

    X = X * P.amp;
    Z = REST_Z + P.amp * (Z - REST_Z);
end

function [alpha, thetaF, thetaT] = ik_teensy(X, Y, Z, Lc, Lf, Lt)
    alpha = atan2d(Y, X);
    r = hypot(X, Y) - Lc;
    if r < 0, r = 0; end
    D = hypot(r, Z);
    if D < 1e-9
        thetaF = 0; thetaT = 0; return;
    end
    cT = (Lf^2 + Lt^2 - D^2) / (2*Lf*Lt);
    cT = max(-1, min(1, cT));
    thetaT = 180 - acosd(cT);
    cF = (Lf^2 + D^2 - Lt^2) / (2*Lf*D);
    cF = max(-1, min(1, cF));
    thetaF = atan2d(Z, r) + acosd(cF);
end

function [Xo, Yo, Zo, projFlag, tooClose, tooFar, D] = clampReachProjected(X, Y, Z, Lc, Lf, Lt)
    alpha = atan2(Y, X);
    rho = hypot(X, Y);
    r = rho - Lc;
    if r < 0, r = 0; end
    D = hypot(r, Z);
    Dmin = abs(Lf - Lt) + 0.01;
    Dmax = (Lf + Lt) - 0.01;
    tooClose = (D < Dmin);
    tooFar   = (D > Dmax);
    projFlag = tooClose || tooFar;
    if projFlag && D > 1e-9
        Dcl = max(Dmin, min(Dmax, D));
        s = Dcl / D;
        r = r*s;
        Z = Z*s;
    end
    rhoNew = Lc + r;
    Xo = rhoNew*cos(alpha);
    Yo = rhoNew*sin(alpha);
    Zo = Z;
end

function t = smooth5(t)
    t = max(0, min(1, t));
    t = t.^3 .* (t .* (t*6 - 15) + 10);
end

function p = normalizePhase(p)
    p = mod(p, 1.0);
    if p < 0, p = p + 1; end
    if p >= 1, p = 0; end
end

function s = yesno(b)
    if b, s = 'YES'; else, s = 'NO'; end
end

%% ===================== PRINT/PLOT FUNCTIONS =====================

function print_diag(tag, legs, sim)
    fprintf('\n=== %s DIAGNOSTICS ===\n', tag);
    for i = 1:numel(legs)
        s = sim.servo(:,:,i);
        fprintf('%s | C[%.1f..%.1f] F[%.1f..%.1f] T[%.1f..%.1f] | proj=%d | viol=%d\n', ...
            legs(i).name, ...
            min(s(:,1)), max(s(:,1)), ...
            min(s(:,2)), max(s(:,2)), ...
            min(s(:,3)), max(s(:,3)), ...
            sum(sim.proj(:,i)), sum(sim.viol(:,i)));
    end
    fprintf('Reach annulus: Dmin=%.2f mm, Dmax=%.2f mm\n', sim.Dmin, sim.Dmax);
end

function plot_results(phase, legs, sim, REST_Z, P)
    nLeg = numel(legs);

    figure('Name','Foot paths (Body frame)'); hold on; grid on; axis equal;
    xlabel('X body (mm)'); ylabel('Y body (mm)'); zlabel('Z body (mm)');
    title('Foot paths (Body frame)');
    for i = 1:nLeg
        Pp = squeeze(sim.footBody(:,:,i));
        plot3(Pp(:,1), Pp(:,2), Pp(:,3), 'LineWidth', 1.3);
    end
    legend({legs.name}, 'Location','bestoutside');
    view(135, 20);

    figure('Name','Servo angles vs phase'); 
    tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
    
    nexttile; hold on; grid on;
    title('Coxa (deg)'); ylabel('deg');
    for i = 1:nLeg, plot(phase, sim.servo(:,1,i), 'LineWidth', 1.1); end
    yline(P.servoMin,'--'); yline(P.servoMax,'--');

    nexttile; hold on; grid on;
    title('Femur (deg)'); ylabel('deg');
    for i = 1:nLeg, plot(phase, sim.servo(:,2,i), 'LineWidth', 1.1); end
    yline(P.servoMin,'--'); yline(P.servoMax,'--');

    nexttile; hold on; grid on;
    title('Tibia (deg)'); xlabel('Phase'); ylabel('deg');
    for i = 1:nLeg, plot(phase, sim.servo(:,3,i), 'LineWidth', 1.1); end
    yline(P.servoMin,'--'); yline(P.servoMax,'--');
    legend({legs.name}, 'Location','bestoutside');
end

function plot_dynamics(phase, dynamics, T, legs, maxVel, maxAcc)
    nLeg = numel(legs);
    jointNames = {'Coxa', 'Femur', 'Tibia'};
    
    % Find index for this T
    idx = find([dynamics.T_results.T] == T, 1);
    theta_dot = dynamics.T_results(idx).theta_dot;
    theta_ddot = dynamics.T_results(idx).theta_ddot;
    
    figure('Name', sprintf('Joint Velocities (T=%.1fs)', T));
    tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
    for j = 1:3
        nexttile; hold on; grid on;
        title(sprintf('%s Velocity', jointNames{j})); ylabel('deg/s');
        for i = 1:nLeg
            plot(phase, theta_dot(:,j,i), 'LineWidth', 1);
        end
        yline(maxVel, 'r--', 'LineWidth', 1.5);
        yline(-maxVel, 'r--', 'LineWidth', 1.5);
        if j == 3, xlabel('Phase'); legend([{legs.name}, {'Limit'}], 'Location','bestoutside'); end
    end
    
    figure('Name', sprintf('Joint Accelerations (T=%.1fs)', T));
    tiledlayout(3,1,'Padding','compact','TileSpacing','compact');
    for j = 1:3
        nexttile; hold on; grid on;
        title(sprintf('%s Acceleration', jointNames{j})); ylabel('deg/s²');
        for i = 1:nLeg
            plot(phase, theta_ddot(:,j,i), 'LineWidth', 1);
        end
        yline(maxAcc, 'r--', 'LineWidth', 1.5);
        yline(-maxAcc, 'r--', 'LineWidth', 1.5);
        if j == 3, xlabel('Phase'); legend([{legs.name}, {'Limit'}], 'Location','bestoutside'); end
    end
end

function plot_stability(phase, stability, legs, sim, P, REST_Z)
    nLeg = numel(legs);
    
    % Stability margin vs phase
    figure('Name', 'Stability Margin');
    subplot(2,1,1);
    plot(phase, stability.margin, 'b-', 'LineWidth', 2);
    hold on; grid on;
    yline(0, 'r--', 'LineWidth', 1.5);
    xlabel('Phase'); ylabel('Stability Margin (mm)');
    title('Stability Margin vs Phase (positive = stable)');
    
    % Mark minimum
    [minM, minIdx] = min(stability.margin);
    plot(phase(minIdx), minM, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
    text(phase(minIdx), minM + 5, sprintf('Min: %.1f mm', minM), 'FontSize', 10);
    
    % Support polygon at minimum margin phase
    subplot(2,1,2);
    hold on; grid on; axis equal;
    title(sprintf('Support Polygon at Phase %.3f (min margin)', phase(minIdx)));
    xlabel('X body (mm)'); ylabel('Y body (mm)');
    
    % Plot all foot positions
    for i = 1:nLeg
        foot = sim.footBody(minIdx, :, i);
        if sim.inStance(minIdx, i)
            plot(foot(1), foot(2), 'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
        else
            plot(foot(1), foot(2), 'ro', 'MarkerSize', 8, 'MarkerFaceColor', 'r');
        end
        text(foot(1)+5, foot(2)+5, legs(i).name, 'FontSize', 9);
    end
    
    % Plot convex hull
    hull = stability.support_poly{minIdx};
    if ~isempty(hull)
        hull_closed = [hull; hull(1,:)];
        plot(hull_closed(:,1), hull_closed(:,2), 'g-', 'LineWidth', 2);
        fill(hull(:,1), hull(:,2), 'g', 'FaceAlpha', 0.2);
    end
    
    % Plot COM
    plot(0, 0, 'kx', 'MarkerSize', 15, 'LineWidth', 3);
    text(5, 5, 'COM', 'FontSize', 10, 'FontWeight', 'bold');
    
    legend('Stance foot', 'Swing foot', 'Support polygon', 'Location', 'bestoutside');
end
```
