function run_sp_digital_twin()
% =========================================================================
%  SINGLE-PHASE INDUCTION MOTOR DIGITAL TWIN & PREDICTIVE MAINTENANCE
%  MATLAB / Simulink / Machine Learning (fitcecoc)
%
%  1) Simulates 5 motor conditions with the Simulink digital twin
%     (Level-2 S-function, main + auxiliary winding + run capacitor)
%  2) Prints / saves the condition-monitoring OUTPUT TABLE
%  3) Builds a synthetic fault dataset and trains a multi-class
%     classifier with fitcecoc (hold-out + 5-fold CV accuracy)
%  4) Runs independent engineering sanity checks
%
%  Needs : MATLAB R2018b+, Simulink (optional, falls back to ODE solver),
%          Statistics and Machine Learning Toolbox (for fitcecoc)
% =========================================================================
clc; close all; rng(7);
mdl   = 'SP_IM_DigitalTwin';
names = {'Healthy','Overload','Capacitor Degradation', ...
         'Stator Resistance Fault','Bearing-Load Modulation'};
tStop = 3;   tWin = 0.5;                 % nominal runs: analyse last 0.5 s

%% ---------- Simulink availability ---------------------------------------
useSL = license('test','Simulink') == 1;
if useSL
    try
        if ~exist([mdl '.slx'],'file'), build_sp_motor_model; end
    catch ME
        warning('Simulink model could not be built (%s). Using ODE solver.', ME.message);
        useSL = false;
    end
end
if useSL, fprintf('Engine: Simulink digital twin (%s.slx)\n\n', mdl);
else,     fprintf('Engine: MATLAB ODE solver (same equations)\n\n'); end

%% ---------- PART 1 : five nominal conditions ----------------------------
nC = numel(names);
F  = zeros(nC,12);   T = cell(nC,1);   Y = cell(nC,1);
for i = 1:nC
    c = nominalCase(i);
    fprintf('Simulating: %-26s ...\n', names{i});
    [T{i},Y{i}] = simulateCase(c, useSL, mdl, tStop);
    F(i,:) = extractFeatures(T{i}, Y{i}, c, tStop, tWin);
end
% feature order: 1 Il 2 Im 3 Ia 4 n 5 slip 6 Te 7 Te_std 8 n_std 9 PF 10 Pin 11 eff 12 Vc
Tbl = table(names(:), F(:,1), F(:,2), F(:,3), F(:,4), F(:,5), F(:,6), ...
            F(:,9), F(:,10), F(:,11), F(:,7), F(:,8), ...
    'VariableNames',{'Condition','LineCurrent_A','MainCurrent_A','AuxCurrent_A', ...
    'Speed_rpm','Slip_pct','Torque_Nm','PowerFactor','InputPower_W', ...
    'Efficiency_pct','TorqueRipple_Nm','SpeedRipple_rpm'});
Tbl{:,2:end} = round(Tbl{:,2:end}, 3);
disp('=========== CONDITION-MONITORING OUTPUT TABLE ===========');
disp(Tbl);
writetable(Tbl,'sp_motor_condition_table.csv');

fprintf(['\nOverload effect: line current %.2f A -> %.2f A RMS, speed %.0f -> %.0f rpm ' ...
         '(slip %.2f%% -> %.2f%%)\n\n'], F(1,1),F(2,1),F(1,4),F(2,4),F(1,5),F(2,5));

%% ---------- Plots ---------------------------------------------------------
col = lines(nC);
figure('Name','Single-phase motor digital twin','Position',[60 40 1150 780]);
subplot(2,2,1); hold on; grid on;
for i = 1:nC, plot(T{i}, Y{i}(:,4), 'Color',col(i,:),'LineWidth',1.2); end
xlabel('Time [s]'); ylabel('Speed [rpm]'); title('Speed run-up, 5 conditions');
legend(names,'Location','southeast','FontSize',7);

subplot(2,2,2); hold on; grid on;
plot(T{1}, Y{1}(:,3),'Color',col(1,:)); plot(T{2}, Y{2}(:,3),'Color',col(2,:));
xlabel('Time [s]'); ylabel('Line current [A]'); title('Line current: Healthy vs Overload');
legend(names(1:2),'Location','northeast');

subplot(2,2,3); hold on; grid on;
for i = [1 3 5]
    m = T{i} > tStop-0.2;
    plot(T{i}(m), Y{i}(m,5),'Color',col(i,:),'LineWidth',1.1);
end
xlabel('Time [s]'); ylabel('Torque [N.m]'); title('Torque pulsation (last 0.2 s)');
legend(names([1 3 5]),'Location','northeast','FontSize',7);

subplot(2,2,4);
bar([F(:,2) F(:,3) F(:,1)]); grid on;
set(gca,'XTickLabel',{'Healthy','Overl.','Cap.Deg.','Rs Fault','Bearing'});
ylabel('RMS current [A]'); legend('Main','Aux','Line','Location','northwest');
title('Winding currents');

%% ---------- PART 2 : ML pipeline (fitcecoc) -------------------------------
nPer = 30;                                % simulations per class
tStopDS = 2;  tWinDS = 0.4;
featNames = {'Il','Im','Ia','Speed','Slip','Te','TeRipple','SpeedRipple','PF','Pin','Eff','Vc'};
X = zeros(nC*nPer, 12);  lbl = strings(nC*nPer,1);  r = 0;
fprintf('Generating synthetic dataset (%d runs) ...\n', nC*nPer);
for k = 1:nC
    for j = 1:nPer
        r = r + 1;
        c = randomCase(k);
        [t,y] = simulateCase(c, false, mdl, tStopDS);   % fast ODE path
        X(r,:) = extractFeatures(t, y, c, tStopDS, tWinDS);
        lbl(r) = names{k};
    end
    fprintf('  class %d/%d done\n', k, nC);
end
X   = X .* (1 + 0.01*randn(size(X)));     % 1 % measurement noise
Ycat = categorical(lbl, names);

cv   = cvpartition(Ycat,'HoldOut',0.25);
tmpl = templateSVM('KernelFunction','rbf','Standardize',true);
mdlML = fitcecoc(X(training(cv),:), Ycat(training(cv)), ...
                 'Learners',tmpl,'Coding','onevsone','ClassNames',categorical(names));
pred    = predict(mdlML, X(test(cv),:));
Ytest   = Ycat(test(cv));
accHold = 100*mean(pred == Ytest);

cvMdl = fitcecoc(X, Ycat, 'Learners',tmpl,'Coding','onevsone', ...
                 'ClassNames',categorical(names),'KFold',5);
accCV = 100*(1 - kfoldLoss(cvMdl));

fprintf('\n=========== ML RESULTS (fitcecoc, SVM-RBF, one-vs-one) ===========\n');
fprintf('Training samples : %d | Test samples : %d\n', sum(training(cv)), sum(test(cv)));
fprintf('Hold-out accuracy: %.2f %%\n', accHold);
fprintf('5-fold CV accuracy: %.2f %%\n\n', accCV);

figure('Name','Fault classification','Position',[200 120 620 520]);
confusionchart(Ytest, pred, 'RowSummary','row-normalized');
title(sprintf('Hold-out confusion matrix  (accuracy %.2f %%)', accHold));

ML = table(accHold, accCV, sum(training(cv)), sum(test(cv)), ...
    'VariableNames',{'HoldOutAccuracy_pct','CV5Accuracy_pct','TrainN','TestN'});
disp(ML);

%% ---------- PART 3 : independent engineering validation -------------------
H = F(1,:);  O = F(2,:);  Cd = F(3,:);  Rs = F(4,:);  Bm = F(5,:);
p = sp_motor_params();
wm   = H(4)*2*pi/60;
TLeq = nominalCase(1).TLmean*(H(4)/1500)^2 + p(11)*wm;      % load + friction
chk = {
 'Healthy slip between 1 and 6 %',                    H(5)>1 && H(5)<6;
 'Healthy torque balance Te = TL + B*w  (error < 3 %)', abs(H(6)-TLeq)/TLeq < 0.03;
 'Healthy: Pin > Pmech and efficiency 50-95 %',       H(11)>50 && H(11)<95;
 'Overload: line current up AND speed down',          O(1)>H(1) && O(4)<H(4);
 'Capacitor degradation: aux current down',           Cd(3)<H(3);
 'Stator resistance fault: input power up, efficiency down', Rs(10)>H(10) && Rs(11)<H(11);
 'Bearing-load modulation: speed ripple up',          Bm(8)>H(8)};
status = repmat({'FAIL'},size(chk,1),1);
status(cell2mat(chk(:,2))) = {'PASS'};
V = table(chk(:,1), status, 'VariableNames',{'Engineering_Check','Result'});
fprintf('=========== ENGINEERING VALIDATION ===========\n');
disp(V);
writetable(V,'sp_motor_validation_table.csv');
writetable(ML,'sp_motor_ml_results.csv');
end

%% ======================= LOCAL FUNCTIONS ================================

function c = nominalCase(i)
c.mp = sp_motor_params();  c.Vrms = 230;  c.TLmean = 2.2;
c.modAmp = 0;  c.modFreq = 12;
switch i
    case 2, c.TLmean = 2.9;                                % overload
    case 3, c.mp(9)  = 0.6*c.mp(9);                        % capacitor -40 %
    case 4, c.mp(1)  = 2.5*c.mp(1); c.mp(6) = 2.5*c.mp(6);% stator resistance x2.5
    case 5, c.TLmean = 2.3; c.modAmp = 0.55; c.modFreq = 12;% bearing-load modulation
end
end

function c = randomCase(k)
c.mp = sp_motor_params();
c.mp(2) = c.mp(2)*(1 + 0.03*randn);          % rotor resistance tolerance
c.Vrms  = 230 + 3*randn;
c.TLmean = 2.0 + 0.4*rand;                   % normal load range
c.modAmp = 0;  c.modFreq = 12;
switch k
    case 2, c.TLmean = 2.8 + 0.6*rand;
    case 3, c.mp(9) = c.mp(9)*(0.45 + 0.30*rand);
    case 4, m = 2 + 1.5*rand; c.mp(1) = c.mp(1)*m; c.mp(6) = c.mp(6)*m;
    case 5, c.TLmean = 1.04*c.TLmean; c.modAmp = c.TLmean*(0.15 + 0.20*rand);
            c.modFreq = 8 + 8*rand;
end
end

function [t,y] = simulateCase(c, useSL, mdl, tStop)
if useSL
    in = Simulink.SimulationInput(mdl);
    in = in.setModelParameter('StopTime', num2str(tStop));
    in = in.setVariable('mp', c.mp);
    in = in.setVariable('Vrms', c.Vrms);
    in = in.setVariable('TL_mean', c.TLmean);
    in = in.setVariable('TL_mod_amp', c.modAmp);
    in = in.setVariable('TL_mod_freq', c.modFreq);
    out = sim(in);
    t = out.y.Time;  y = out.y.Data;
    if size(y,1) ~= numel(t), y = squeeze(y).'; end
else
    uf   = @(tt) [sqrt(2)*c.Vrms*sin(2*pi*50*tt); ...
                  c.TLmean + c.modAmp*sin(2*pi*c.modFreq*tt)];
    opts = odeset('RelTol',1e-4,'AbsTol',1e-6,'MaxStep',4e-4);
    [t,x] = ode23tb(@(tt,xx) sp_motor_dynamics(xx,uf(tt),c.mp(:)), [0 tStop], zeros(6,1), opts);
    y = zeros(numel(t),6);
    for k = 1:numel(t)
        [~,yk] = sp_motor_dynamics(x(k,:).', uf(t(k)), c.mp(:));
        y(k,:) = yk.';
    end
end
end

function f = extractFeatures(t, y, c, tStop, tWin)
tw = (tStop - tWin):1e-4:tStop;                 % uniform window (steady state)
[t,iu] = unique(t);  y = y(iu,:);               % guard against repeated time stamps
Yw = interp1(t, y, tw(:), 'linear');
vs = sqrt(2)*c.Vrms*sin(2*pi*50*tw(:));
rmsf = @(x) sqrt(mean(x.^2));
im = Yw(:,1); ia = Yw(:,2); il = Yw(:,3); n = Yw(:,4); Te = Yw(:,5); vc = Yw(:,6);
Pin  = mean(vs.*il);
Pem  = mean(Te)*mean(n)*2*pi/60;
f = [ rmsf(il), rmsf(im), rmsf(ia), mean(n), (1500-mean(n))/1500*100, ...
      mean(Te), std(Te), std(n), Pin/(c.Vrms*rmsf(il)), Pin, 100*Pem/Pin, rmsf(vc) ];
end
