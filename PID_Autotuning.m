%% Adaptive PI Auto-Tuning with Dynamic Stopping Criteria for Solenoid Control
clear; clc; close all;
% --- Initial conditions ---
kp = 50;
ki = 10;
dkp = 10;
dki = 2;
best_cost = inf;
best_kp = kp;
best_ki = ki;
J_prev = inf;

% --- Hardware-safe limits for solenoid control ---
KP_MAX = 500;
KI_MAX = 50;
KP_MIN = 0.1;
KI_MIN = 0.1;
% --- Stopping criteria parameters ---
max_consecutive_increases = 3;  % Stop if cost increases this many times consecutively
consecutive_increase_count = 0;
min_cost_improvement = 0.001;   % Minimum relative improvement to continue
stagnation_threshold = 5;       % Stop if no improvement for this many iterations
stagnation_count = 0;
fprintf('\n--- Adaptive PI Auto-Tuning for Solenoid Control (Dynamic Stopping) ---\n');
fprintf('Hardware Limits: Kp ≤ %d, Ki ≤ %d\n', KP_MAX, KI_MAX);
fprintf('Stopping Criteria:\n');
fprintf('  • Cost increases %d times consecutively\n', max_consecutive_increases);
fprintf('  • Both Kp and Ki reach hardware limits\n');
fprintf('  • No improvement for %d iterations\n', stagnation_threshold);
fprintf('---------------------------------------------------------------------------------\n');
fprintf('Iter | Kp      | Ki      | Err   | OS(%%) | Ts(s) | Cost     | ΔKp    | ΔKi    | Status\n');
fprintf('---------------------------------------------------------------------------------------------\n');

iter = 0;
while true
iter = iter + 1;

% Assign current gains to Simulink model
assignin('base','kp',kp);
assignin('base','ki',ki);

% --- Simulate model ---
try
simOut = sim('pid_testing','StopTime','100','SaveOutput','on');
catch ME
fprintf('❌ Simulation failed: %s\n',ME.message);
break;
end
% --- Extract simulation data ---
y = simOut.get('outPlant').Data;
t = simOut.get('outPlant').Time;
r = simOut.get('setpoint').Data;
e = r - y;
% --- Compute performance metrics ---
ss_error = abs(e(end));
overshoot = max(0,(max(y)-r(end))/r(end)*100);
idx_settle = find(abs(y-r(end))>0.02*abs(r(end)),1,'last');
if isempty(idx_settle)
settling_time = 0;
else
settling_time = t(idx_settle);
end
% ATSE cost function (time-weighted squared error)
J = trapz(t, t .* (e.^2));

% --- Determine iteration status ---
if J < best_cost
cost_improvement = (best_cost - J) / best_cost;
if cost_improvement > min_cost_improvement
status_msg = '✓ Improved';
consecutive_increase_count = 0;
stagnation_count = 0;
else
status_msg = '≈ Minor';
stagnation_count = stagnation_count + 1;
end
elseif J > J_prev
status_msg = '↑ Worse';
consecutive_increase_count = consecutive_increase_count + 1;
stagnation_count = stagnation_count + 1;
else
status_msg = '= Same';
stagnation_count = stagnation_count + 1;
end
% --- Display current iteration results ---
fprintf('%4d | %7.3f | %7.3f | %5.3f | %4.1f | %5.1f | %8.3f | %6.3f | %6.3f | %s\n',...
iter, kp, ki, ss_error, overshoot, settling_time, J, dkp, dki, status_msg);

% --- Plot EVERY iteration ---
figure;
plot(t,y,'b','LineWidth',1.5); hold on;
plot(t,r,'r--','LineWidth',1.3);
grid on;
xlabel('Time (s)');
ylabel('Output');
title(sprintf('Iter %d: Kp=%.3f, Ki=%.3f, Cost=%.3f [%s]',iter,kp,ki,J,status_msg));
legend('Output','Setpoint','Location','best');
drawnow;
% --- Check stopping criteria ---
at_kp_limit = (kp >= KP_MAX - 0.01);
at_ki_limit = (ki >= KI_MAX - 0.01);

% Stopping condition 1: Both gains at hardware limits
if at_kp_limit && at_ki_limit
fprintf('\n🛑 STOP: Both Kp and Ki reached hardware limits!\n');
fprintf('   Kp = %.3f (limit: %d), Ki = %.3f (limit: %d)\n', kp, KP_MAX, ki, KI_MAX);
break;
end

% Stopping condition 2: Cost increasing consecutively
if consecutive_increase_count >= max_consecutive_increases
fprintf('\n🛑 STOP: Cost increased %d consecutive times!\n', consecutive_increase_count);
fprintf('   Current cost: %.3f, Best cost: %.3f\n', J, best_cost);
break;
end

% Stopping condition 3: Stagnation (no improvement)
if stagnation_count >= stagnation_threshold && iter > 10
fprintf('\n🛑 STOP: No significant improvement for %d iterations!\n', stagnation_threshold);
fprintf('   Best cost achieved: %.3f\n', best_cost);
break;
end

% Safety limit: Maximum iterations
if iter >= 50
fprintf('\n⚠  STOP: Maximum iteration limit (50) reached!\n');
break;
end

% --- Adaptive step-size logic based on cost trends ---
% --- Adaptive step-size logic based on cost trends ---
if iter > 1
    if J < J_prev
        % SUCCESS: We are moving in the right direction!
        % Don't slow down. Accelerate slightly to get there faster.
        dkp = min(dkp * 1.2, 50);  % Increase step size by 20%, max step 50
        dki = min(dki * 1.2, 20);  % Increase integral step
        
        % Reset stagnation because we are improving
        stagnation_count = 0; 
        
    elseif J > J_prev
        % FAILURE: We went too far or realized it's worse.
        % Now we slow down and reverse.
        dkp = max(dkp * 0.5, 0.5); % Cut step size in half
        dki = max(dki * 0.5, 0.1);
        
        % Reverse direction for next loop (simple implementation)
        kp = kp - dkp; 
        ki = ki - dki;
    else
        % Stagnation
        dkp = dkp * 1.1; % Try a kick to get moving
    end
end
% Store best cost and gains
if J < best_cost
best_cost = J;
best_kp = kp;
best_ki = ki;
end

% Store current cost for next iteration comparison
J_prev = J;

% --- Directional tuning logic (BOTH Kp AND Ki adapt) ---
kp_old = kp;
ki_old = ki;

if ss_error > 0.2 * abs(r(end))
% Large steady-state error → increase both
kp = kp + dkp;
ki = ki + 0.3 * dki;

elseif overshoot > 5
% Overshoot too high → reduce Kp, increase Ki
kp = kp - 0.5 * dkp;
ki = ki + 0.7 * dki;

elseif ss_error > 0.02 * abs(r(end))
% Small steady-state error → focus on integral
kp = kp + 0.3 * dkp;
ki = ki + dki;

else
% Good response → fine-tune both
if ~at_kp_limit && ~at_ki_limit
kp = kp + 0.2 * dkp;
ki = ki + 0.2 * dki;
elseif ~at_kp_limit
kp = kp + 0.3 * dkp;
elseif ~at_ki_limit
ki = ki + 0.3 * dki;
end
end

% --- Apply hardware-safe limits ---
kp = max(min(kp, KP_MAX), KP_MIN);
ki = max(min(ki, KI_MAX), KI_MIN);

% Warn if limits are reached
if kp >= KP_MAX && kp_old < KP_MAX
fprintf('      ⚠  Kp reached hardware limit (%d)\n', KP_MAX);
end
if ki >= KI_MAX && ki_old < KI_MAX
fprintf('      ⚠  Ki reached hardware limit (%d)\n', KI_MAX);
end

end

fprintf('\n--- Auto-Tuning Completed ---\n');
fprintf('Final Gains: Kp = %.3f | Ki = %.3f | Final Cost = %.3f\n', best_kp, best_ki, best_cost);
fprintf('Total Iterations: %d\n', iter);
fprintf('\n📊 Hardware Compliance: Kp ≤ %d ✓ | Ki ≤ %d ✓\n', KP_MAX, KI_MAX);

% --- Final comparison plot ---
figure('Name','Final Optimized Response','NumberTitle','off','Position',[100 100 1000 600]);
assignin('base','kp',best_kp);
assignin('base','ki',best_ki);
simOut_final = sim('pid_testing','StopTime','100','SaveOutput','on');
y_final = simOut_final.get('outPlant').Data;
t_final = simOut_final.get('outPlant').Time;
r_final = simOut_final.get('setpoint').Data;

subplot(2,1,1);
plot(t_final, y_final, 'b', 'LineWidth', 2); hold on;
plot(t_final, r_final, 'r--', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('Output');
title(sprintf('Final Optimized Response (Hardware-Safe): Kp=%.3f, Ki=%.3f', best_kp, best_ki));
legend('Optimized Output','Setpoint','Location','best');

% --- Error plot ---
subplot(2,1,2);
e_final = r_final - y_final;
plot(t_final, e_final, 'r', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('Error');
title('Tracking Error Over Time');

% --- Performance summary ---
fprintf('\n--- Performance Summary ---\n');
fprintf('Steady-State Error: %.4f\n', abs(e_final(end)));
fprintf('Maximum Overshoot: %.2f%%\n', max(0,(max(y_final)-r_final(end))/r_final(end)*100));
fprintf('Settling Time: %.2fs (2%% criterion)\n', settling_time);
fprintf('ATSE Cost: %.3f\n', best_cost);