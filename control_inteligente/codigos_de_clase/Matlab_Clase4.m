%% =========================================================
%  FUZZY TOOLBOX - MATLAB
%  Topic: Mamdani Fuzzy Inference System — Full Pipeline
%  Example 7.3 (Berenji, 1992a)
%  Course: Control Inteligente (MT5307) - UTEC
%  Author: Ivan Yupanqui
%% =========================================================
%
%  PROBLEM STATEMENT
%  -----------------
%  Two inputs : x  (universe [0, 10])
%               y  (universe [0, 13])
%  One output : z  (universe [0, 11])
%
%  Rule 1: IF x is A1  AND  y is B1  THEN z is C1
%  Rule 2: IF x is A2  AND  y is B2  THEN z is C2
%
%  Membership functions (all triangular):
%    A1(x): trimf, rising  from 2→5, falling  5→8
%    A2(x): trimf, rising  from 3→6, falling  6→9
%    B1(y): trimf, rising  from 5→8, falling  8→11
%    B2(y): trimf, rising  from 4→7, falling  7→10
%    C1(z): trimf, rising  from 1→4, falling  4→7
%    C2(z): trimf, rising  from 3→6, falling  6→9
%
%  Sensor readings at t1:  x0 = 4,  y0 = 8
%
%  Goal: compute the crisp control output z* using the full
%        Mamdani inference pipeline:
%          1. Fuzzification
%          2. Rule evaluation  (AND = min)
%          3. Implication      (min / clipping)
%          4. Aggregation      (max)
%          5. Defuzzification  (centroid, bisector, mom, som, lom)
%
%% =========================================================

clear; clc; close all;

%% =========================================================
%  SECTION 1: BUILD THE MAMDANI FIS USING mamfis (R2019b+)
%            or the legacy  newfis / addvar / addmf / addrule
%% =========================================================

% Create a new Mamdani FIS object
fis = mamfis('Name', 'Example7p3', ...
             'AndMethod',        'min', ...   % AND  = minimum
             'OrMethod',         'max', ...   % OR   = maximum
             'ImplicationMethod','min', ...   % implication = clipping
             'AggregationMethod','max', ...   % aggregation = union
             'DefuzzificationMethod','centroid'); % default defuzz

% ---- INPUT 1:  x  ----
fis = addInput(fis, [0 10], 'Name', 'x');

%  A1: trimf [2 5 8]  -> rising edge 2→5, peak 5, falling 5→8
fis = addMF(fis, 'x', 'trimf', [2 5 8],  'Name', 'A1');

%  A2: trimf [3 6 9]  -> rising edge 3→6, peak 6, falling 6→9
fis = addMF(fis, 'x', 'trimf', [3 6 9],  'Name', 'A2');

% ---- INPUT 2:  y  ----
fis = addInput(fis, [0 13], 'Name', 'y');

%  B1: trimf [5 8 11]
fis = addMF(fis, 'y', 'trimf', [5 8 11], 'Name', 'B1');

%  B2: trimf [4 7 10]
fis = addMF(fis, 'y', 'trimf', [4 7 10], 'Name', 'B2');

% ---- OUTPUT:  z  ----
fis = addOutput(fis, [0 11], 'Name', 'z');

%  C1: trimf [1 4 7]
fis = addMF(fis, 'z', 'trimf', [1 4 7],  'Name', 'C1');

%  C2: trimf [3 6 9]
fis = addMF(fis, 'z', 'trimf', [3 6 9],  'Name', 'C2');

% ---- RULES ----
% Rule format (for addRule):
%   [antecedent_indices  consequent_indices  weight  connection]
%   antecedent: [mf_index_for_x  mf_index_for_y]
%   consequent: [mf_index_for_z]
%   weight    : 1 (full weight)
%   connection: 1 = AND,  2 = OR
%
%  Rule 1: IF x is A1(1) AND y is B1(1) THEN z is C1(1)
%  Rule 2: IF x is A2(2) AND y is B2(2) THEN z is C2(2)

ruleList = [1 1 1 1 1;   % Rule 1
            2 2 2 1 1];  % Rule 2

fis = addRule(fis, ruleList);

fprintf('=== FIS Structure ===\n');
disp(fis);

%% =========================================================
%  SECTION 2: FUZZIFICATION  —  evaluate input MFs at (x0, y0)
%% =========================================================

x0 = 4;   % sensor reading for x at t1
y0 = 8;   % sensor reading for y at t1

fprintf('=== FUZZIFICATION  at  x0 = %g,  y0 = %g ===\n', x0, y0);

mu_A1 = trimf(x0, [2 5 8]);   % membership of x0 in A1
mu_A2 = trimf(x0, [3 6 9]);   % membership of x0 in A2
mu_B1 = trimf(y0, [5 8 11]);  % membership of y0 in B1
mu_B2 = trimf(y0, [4 7 10]);  % membership of y0 in B2

fprintf('  mu_A1(x0=%.0f) = %.4f\n', x0, mu_A1);
fprintf('  mu_A2(x0=%.0f) = %.4f\n', x0, mu_A2);
fprintf('  mu_B1(y0=%.0f) = %.4f\n', y0, mu_B1);
fprintf('  mu_B2(y0=%.0f) = %.4f\n\n', y0, mu_B2);

%% =========================================================
%  SECTION 3: RULE EVALUATION  —  AND = min (firing strengths)
%% =========================================================

% AND method: firing strength = min(premise memberships)
alpha1 = min(mu_A1, mu_B1);   % firing strength of Rule 1
alpha2 = min(mu_A2, mu_B2);   % firing strength of Rule 2

fprintf('=== RULE EVALUATION  (AND = min) ===\n');
fprintf('  alpha1 = min(mu_A1, mu_B1) = min(%.4f, %.4f) = %.4f\n', ...
        mu_A1, mu_B1, alpha1);
fprintf('  alpha2 = min(mu_A2, mu_B2) = min(%.4f, %.4f) = %.4f\n\n', ...
        mu_A2, mu_B2, alpha2);

%% =========================================================
%  SECTION 4: IMPLICATION  —  clip each consequent MF
%% =========================================================

z_vec = linspace(0, 11, 500);   % output universe for manual computation

% Full (unclipped) output MFs
C1_full = trimf(z_vec, [1 4 7]);
C2_full = trimf(z_vec, [3 6 9]);

% Clipped MFs (min implication): cap each MF at its firing strength
C1_clipped = min(alpha1, C1_full);
C2_clipped = min(alpha2, C2_full);

fprintf('=== IMPLICATION  (clipping) ===\n');
fprintf('  C1 clipped at alpha1 = %.4f\n', alpha1);
fprintf('  C2 clipped at alpha2 = %.4f\n\n', alpha2);

%% =========================================================
%  SECTION 5: AGGREGATION  —  pointwise maximum of clipped MFs
%% =========================================================

mf_agg = max(C1_clipped, C2_clipped);

fprintf('=== AGGREGATION  (max / union) ===\n');
fprintf('  mf_agg = max(C1_clipped, C2_clipped)\n\n');

%% =========================================================
%  SECTION 6: DEFUZZIFICATION  —  five methods (manual)
%% =========================================================

z_centroid = defuzz(z_vec, mf_agg, 'centroid');
z_bisector = defuzz(z_vec, mf_agg, 'bisector');
z_mom      = defuzz(z_vec, mf_agg, 'mom');
z_som      = defuzz(z_vec, mf_agg, 'som');
z_lom      = defuzz(z_vec, mf_agg, 'lom');

fprintf('=== DEFUZZIFICATION ===\n');
fprintf('  Centroid (COG)       : z* = %.4f\n', z_centroid);
fprintf('  Bisector             : z* = %.4f\n', z_bisector);
fprintf('  Middle of Max  (MOM) : z* = %.4f\n', z_mom);
fprintf('  Smallest of Max(SOM) : z* = %.4f\n', z_som);
fprintf('  Largest of Max (LOM) : z* = %.4f\n', z_lom);

%% =========================================================
%  SECTION 7: TOOLBOX EVALUATION  —  evalfis() cross-check
%% =========================================================
% evalfis computes the entire inference pipeline internally.
% The result should match our manual centroid above.

z_toolbox = evalfis(fis, [x0, y0]);

fprintf('\n=== TOOLBOX (evalfis) cross-check ===\n');
fprintf('  evalfis([x0=%.0f, y0=%.0f]) = %.4f  (defuzz: centroid)\n', ...
        x0, y0, z_toolbox);
fprintf('  Manual centroid             = %.4f\n', z_centroid);
fprintf('  Difference                  = %.2e\n\n', ...
        abs(z_toolbox - z_centroid));


%% =========================================================
%  SECTION 8: FIGURES
%% =========================================================

% ---- Figure 1: Input Membership Functions + Fuzzification ----
figure('Name','Input MFs & Fuzzification','NumberTitle','off', ...
       'Color','w','Position',[50 300 800 380]);

subplot(1,2,1);
x_vec = linspace(0,10,400);
plot(x_vec, trimf(x_vec,[2 5 8]), 'b',  'LineWidth',2); hold on;
plot(x_vec, trimf(x_vec,[3 6 9]), 'r',  'LineWidth',2);
xline(x0,'k--','LineWidth',1.4);
plot(x0, mu_A1, 'bo','MarkerSize',8,'MarkerFaceColor','b');
plot(x0, mu_A2, 'ro','MarkerSize',8,'MarkerFaceColor','r');
% drop-down lines
plot([x0 x0],[0 mu_A1],'b:','LineWidth',1); 
plot([x0 x0],[0 mu_A2],'r:','LineWidth',1);
title('Input x  — Fuzzification','FontSize',12);
xlabel('x'); ylabel('\mu(x)');
legend(sprintf('A_1  \\mu=%.2f',mu_A1), sprintf('A_2  \\mu=%.2f',mu_A2), ...
       sprintf('x_0=%.0f',x0),'Location','best');
ylim([-0.05 1.15]); grid on; hold off;

subplot(1,2,2);
y_vec = linspace(0,13,400);
plot(y_vec, trimf(y_vec,[5 8 11]),'b','LineWidth',2); hold on;
plot(y_vec, trimf(y_vec,[4 7 10]),'r','LineWidth',2);
xline(y0,'k--','LineWidth',1.4);
plot(y0, mu_B1,'bo','MarkerSize',8,'MarkerFaceColor','b');
plot(y0, mu_B2,'ro','MarkerSize',8,'MarkerFaceColor','r');
plot([y0 y0],[0 mu_B1],'b:','LineWidth',1);
plot([y0 y0],[0 mu_B2],'r:','LineWidth',1);
title('Input y  — Fuzzification','FontSize',12);
xlabel('y'); ylabel('\mu(y)');
legend(sprintf('B_1  \\mu=%.2f',mu_B1), sprintf('B_2  \\mu=%.2f',mu_B2), ...
       sprintf('y_0=%.0f',y0),'Location','best');
ylim([-0.05 1.15]); grid on; hold off;
sgtitle(sprintf('Step 1: Fuzzification   (x_0 = %g,  y_0 = %g)', x0, y0), ...
        'FontSize',13,'FontWeight','bold');

% ---- Figure 2: Implication + Aggregation + Defuzzification ----
figure('Name','Inference Pipeline','NumberTitle','off', ...
       'Color','w','Position',[50 50 1100 500]);

subplot(1,4,1);
fill(z_vec, C1_full,  [0.85 0.92 1], 'EdgeColor','none'); hold on;
plot(z_vec, C1_full,  'b:', 'LineWidth',1.2);
fill(z_vec, C1_clipped,[0.3 0.5 1.0],'FaceAlpha',0.5,'EdgeColor','none');
plot(z_vec, C1_clipped,'b','LineWidth',2);
yline(alpha1,'b--','LineWidth',1.2);
title(sprintf('Rule 1 — C_1 clipped\n\\alpha_1 = %.4f', alpha1),'FontSize',11);
xlabel('z'); ylabel('\mu(z)'); ylim([-0.05 1.15]); grid on; hold off;

subplot(1,4,2);
fill(z_vec, C2_full,   [1 0.88 0.88],'EdgeColor','none'); hold on;
plot(z_vec, C2_full,   'r:','LineWidth',1.2);
fill(z_vec, C2_clipped,[1 0.3 0.3],'FaceAlpha',0.5,'EdgeColor','none');
plot(z_vec, C2_clipped,'r','LineWidth',2);
yline(alpha2,'r--','LineWidth',1.2);
title(sprintf('Rule 2 — C_2 clipped\n\\alpha_2 = %.4f', alpha2),'FontSize',11);
xlabel('z'); ylim([-0.05 1.15]); grid on; hold off;

subplot(1,4,3);
fill(z_vec, mf_agg,[0.88 1 0.88],'EdgeColor','none'); hold on;
plot(z_vec, C1_clipped,'b:','LineWidth',1.2);
plot(z_vec, C2_clipped,'r:','LineWidth',1.2);
plot(z_vec, mf_agg,'k','LineWidth',2.5);
title('Aggregated output\n(max of clipped MFs)','FontSize',11);
xlabel('z'); ylim([-0.05 1.15]); grid on; hold off;

subplot(1,4,4);
fill(z_vec, mf_agg,[0.88 1 0.88],'EdgeColor','none'); hold on;
plot(z_vec, mf_agg,'k','LineWidth',2.5);
% All five defuzz lines
xline(z_som,      '--','Color',[0.6 0.6 0.6],'LineWidth',1.2,'Label','SOM','LabelVerticalAlignment','bottom');
xline(z_mom,      '--','Color',[0.6 0.6 0.6],'LineWidth',1.2,'Label','MOM','LabelVerticalAlignment','bottom');
xline(z_lom,      '--','Color',[0.6 0.6 0.6],'LineWidth',1.2,'Label','LOM','LabelVerticalAlignment','bottom');
xline(z_bisector, '--','Color',[0.5 0 0.8],  'LineWidth',1.2,'Label','bisector','LabelVerticalAlignment','middle');
xline(z_centroid, '-', 'Color','r',           'LineWidth',2,  'Label','centroid','LabelVerticalAlignment','top');
plot(z_centroid, interp1(z_vec,mf_agg,z_centroid),'ro','MarkerSize',8,'MarkerFaceColor','r');
title(sprintf('Defuzzification\nCentroid z^* = %.4f', z_centroid),'FontSize',11);
xlabel('z'); ylim([-0.55 1.15]); grid on; hold off;

sgtitle('Steps 2–5: Implication → Aggregation → Defuzzification', ...
        'FontSize',13,'FontWeight','bold');

% ---- Figure 3: plotfis — FIS structure overview ----
figure('Name','FIS Structure','NumberTitle','off','Color','w');
plotfis(fis);

% ---- Figure 4: ruleview — interactive inference viewer ----
ruleview(fis);

% ---- Figure 5: Surface view of z*(x,y) ----
figure('Name','Output Surface','NumberTitle','off', ...
       'Color','w','Position',[200 100 560 420]);
gensurf(fis);
title('Control Surface  z^*(x,y)','FontSize',13);
xlabel('x'); ylabel('y'); zlabel('z^*');
hold on;
% Mark the operating point
z_op = evalfis(fis,[x0,y0]);
plot3(x0, y0, z_op, 'ro','MarkerSize',10,'MarkerFaceColor','r');
text(x0+0.2, y0+0.2, z_op+0.3, sprintf('(%.0f,%.0f) \\rightarrow z^*=%.3f',x0,y0,z_op), ...
     'FontSize',10,'Color','r','FontWeight','bold');
hold off;