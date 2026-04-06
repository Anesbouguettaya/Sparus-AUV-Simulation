%% ========================================================================
%  SPARUS AUV - INITIALISATION DES PARAMÈTRES
%  Projet: Simulation du Véhicule Sous-Marin Autonome Sparus AUV
%  Auteur: Anas Bouguettaya
%  Université de Toulon - Master Robotique et Intelligence Artificielle
%  Date: 2024
%  ========================================================================

clear all;
close all;
clc;

fprintf('=== Initialisation des paramètres du Sparus AUV ===\n\n');

%% Paramètres physiques du véhicule
% Dimensions principales
L = 1.6;           % Longueur totale [m]
D = 0.23;          % Diamètre du corps [m]
m = 52;            % Masse [kg]

% Moments d'inertie (approximation corps cylindrique)
Ixx = 0.5 * m * (D/2)^2;              % Moment d'inertie autour de x
Iyy = (1/12) * m * (3*(D/2)^2 + L^2); % Moment d'inertie autour de y
Izz = Iyy;                             % Moment d'inertie autour de z

fprintf('Paramètres physiques:\n');
fprintf('  Longueur: %.2f m\n', L);
fprintf('  Diamètre: %.2f m\n', D);
fprintf('  Masse: %.1f kg\n', m);

%% Paramètres hydrodynamiques
% Densité de l'eau de mer
rho = 1025;        % [kg/m^3]

% Coefficients de masse ajoutée (approximation corps élancé)
Xu_dot = -0.1 * m;      % Masse ajoutée en surge
Yv_dot = -0.5 * m;      % Masse ajoutée en sway
Zw_dot = -0.5 * m;      % Masse ajoutée en heave
Kp_dot = -0.1 * Ixx;    % Masse ajoutée en roll
Mq_dot = -0.3 * Iyy;    % Masse ajoutée en pitch
Nr_dot = -0.3 * Izz;    % Masse ajoutée en yaw

% Coefficients de traînée linéaire
Xu = -5;           % Traînée linéaire en surge
Yv = -20;          % Traînée linéaire en sway
Zw = -20;          % Traînée linéaire en heave
Kp = -1;           % Traînée linéaire en roll
Mq = -5;           % Traînée linéaire en pitch
Nr = -5;           % Traînée linéaire en yaw

% Coefficients de traînée quadratique
Xuu = -10;         % Traînée quadratique en surge
Yvv = -50;         % Traînée quadratique en sway
Zww = -50;         % Traînée quadratique en heave
Kpp = -0.5;        % Traînée quadratique en roll
Mqq = -10;         % Traînée quadratique en pitch
Nrr = -10;         % Traînée quadratique en yaw

fprintf('\nParamètres hydrodynamiques chargés.\n');

%% Matrices du système
% Matrice de masse (masse réelle + masse ajoutée)
M_RB = diag([m, m, m, Ixx, Iyy, Izz]);
M_A = -diag([Xu_dot, Yv_dot, Zw_dot, Kp_dot, Mq_dot, Nr_dot]);
M = M_RB + M_A;

% Matrice de traînée linéaire
D_linear = -diag([Xu, Yv, Zw, Kp, Mq, Nr]);

% Matrice de traînée quadratique (dépend de la vitesse)
% Sera calculée dans la simulation

fprintf('\nMatrices du système construites.\n');

%% Paramètres des propulseurs
% Configuration des propulseurs
n_thrusters = 3;   % Nombre de propulseurs
T_max = 100;       % Force maximale par propulseur [N]

% Positions des propulseurs par rapport au centre de gravité
thruster_pos = [
    -0.7, 0, 0;     % Propulseur arrière (surge)
    0, 0, 0.1;      % Propulseur vertical (heave)
    0.5, 0, 0       % Propulseur avant
];

fprintf('\nConfiguration des propulseurs:\n');
fprintf('  Nombre de propulseurs: %d\n', n_thrusters);
fprintf('  Force maximale: %.0f N\n', T_max);

%% Paramètres de simulation
dt = 0.01;         % Pas de temps [s]
T_sim = 60;        % Durée de simulation [s]
t = 0:dt:T_sim;    % Vecteur temps

fprintf('\nParamètres de simulation:\n');
fprintf('  Pas de temps: %.3f s\n', dt);
fprintf('  Durée: %.0f s\n', T_sim);

%% Conditions initiales
eta0 = [0; 0; 0; 0; 0; 0];    % Position initiale [x, y, z, phi, theta, psi]
nu0 = [0; 0; 0; 0; 0; 0];     % Vitesse initiale [u, v, w, p, q, r]

fprintf('\nConditions initiales définies.\n');

%% Paramètres du contrôleur PID
% Contrôle de profondeur
Kp_depth = 50;
Ki_depth = 5;
Kd_depth = 20;

% Contrôle de cap
Kp_heading = 30;
Ki_heading = 2;
Kd_heading = 10;

% Contrôle de vitesse
Kp_speed = 100;
Ki_speed = 10;
Kd_speed = 5;

fprintf('\nParamètres du contrôleur PID définis.\n');

%% Sauvegarde des paramètres
params = struct();
params.L = L;
params.D = D;
params.m = m;
params.rho = rho;
params.M = M;
params.D_linear = D_linear;
params.dt = dt;
params.T_sim = T_sim;
params.t = t;
params.eta0 = eta0;
params.nu0 = nu0;

save('auv_parameters.mat', 'params');

fprintf('\n=== Initialisation terminée ===\n');
fprintf('Paramètres sauvegardés dans auv_parameters.mat\n');
