%% ========================================================================
%  SPARUS AUV - SIMULATION PRINCIPALE
%  Projet: Simulation du Véhicule Sous-Marin Autonome Sparus AUV
%  Auteur: Anas Bouguettaya
%  Université de Toulon - Master Robotique et Intelligence Artificielle
%  Date: 2024
%  ========================================================================

clear all;
close all;
clc;

fprintf('\n');
fprintf('╔════════════════════════════════════════════════════════════════╗\n');
fprintf('║     SIMULATION DU VÉHICULE SOUS-MARIN SPARUS AUV              ║\n');
fprintf('║     Auteur: Anas Bouguettaya                                   ║\n');
fprintf('║     Université de Toulon - Master Robotique et IA             ║\n');
fprintf('╚════════════════════════════════════════════════════════════════╝\n');
fprintf('\n');

%% Initialisation
fprintf('>>> Chargement des paramètres...\n');
run('init_parameters.m');
load('auv_parameters.mat');

%% Configuration de la simulation
sim_type = 'combined';  % Options: 'surge', 'heave', 'yaw', 'combined'

fprintf('>>> Type de simulation: %s\n', sim_type);

%% Initialisation des vecteurs d'état
N = length(params.t);
eta_history = zeros(6, N);  % Historique des positions
nu_history = zeros(6, N);   % Historique des vitesses
tau_history = zeros(6, N);  % Historique des commandes

% Conditions initiales
eta = params.eta0;
nu = params.nu0;

eta_history(:,1) = eta;
nu_history(:,1) = nu;

%% Consignes
switch sim_type
    case 'surge'
        % Test de mouvement avant
        u_ref = 1.0;    % Vitesse de référence [m/s]
        z_ref = 0;      % Profondeur de référence [m]
        psi_ref = 0;    % Cap de référence [rad]
        
    case 'heave'
        % Test de plongée
        u_ref = 0;
        z_ref = -5;     % Plongée à 5m
        psi_ref = 0;
        
    case 'yaw'
        % Test de rotation
        u_ref = 0.5;
        z_ref = 0;
        psi_ref = pi/2;  % Rotation de 90°
        
    case 'combined'
        % Trajectoire combinée
        u_ref = 0.8;
        z_ref = -3;
        psi_ref = pi/4;
end

%% Paramètres du contrôleur PID
Kp_depth = 50; Ki_depth = 5; Kd_depth = 20;
Kp_heading = 30; Ki_heading = 2; Kd_heading = 10;
Kp_speed = 100; Ki_speed = 10; Kd_speed = 5;

% Variables d'intégration pour le PID
error_depth_int = 0;
error_heading_int = 0;
error_speed_int = 0;

error_depth_prev = 0;
error_heading_prev = 0;
error_speed_prev = 0;

%% Boucle de simulation
fprintf('>>> Début de la simulation...\n');
tic;

for k = 2:N
    dt = params.dt;
    
    %% Calcul des erreurs
    error_speed = u_ref - nu(1);
    error_depth = z_ref - eta(3);
    error_heading = psi_ref - eta(6);
    
    % Normalisation de l'erreur de cap
    error_heading = atan2(sin(error_heading), cos(error_heading));
    
    %% Contrôleur PID
    % Intégration
    error_depth_int = error_depth_int + error_depth * dt;
    error_heading_int = error_heading_int + error_heading * dt;
    error_speed_int = error_speed_int + error_speed * dt;
    
    % Dérivée
    error_depth_dot = (error_depth - error_depth_prev) / dt;
    error_heading_dot = (error_heading - error_heading_prev) / dt;
    error_speed_dot = (error_speed - error_speed_prev) / dt;
    
    % Commandes PID
    tau_surge = Kp_speed * error_speed + Ki_speed * error_speed_int + Kd_speed * error_speed_dot;
    tau_heave = Kp_depth * error_depth + Ki_depth * error_depth_int + Kd_depth * error_depth_dot;
    tau_yaw = Kp_heading * error_heading + Ki_heading * error_heading_int + Kd_heading * error_heading_dot;
    
    % Saturation des commandes
    tau_surge = max(min(tau_surge, 100), -100);
    tau_heave = max(min(tau_heave, 50), -50);
    tau_yaw = max(min(tau_yaw, 30), -30);
    
    % Vecteur de commande
    tau = [tau_surge; 0; tau_heave; 0; 0; tau_yaw];
    
    % Mise à jour des erreurs précédentes
    error_depth_prev = error_depth;
    error_heading_prev = error_heading;
    error_speed_prev = error_speed;
    
    %% Intégration du modèle dynamique (Euler)
    [nu_dot, eta_dot] = dynamics_model(nu, eta, tau, params);
    
    nu = nu + nu_dot * dt;
    eta = eta + eta_dot * dt;
    
    %% Sauvegarde de l'historique
    eta_history(:,k) = eta;
    nu_history(:,k) = nu;
    tau_history(:,k) = tau;
    
    %% Affichage de progression
    if mod(k, round(N/10)) == 0
        fprintf('    Progression: %d%%\n', round(100*k/N));
    end
end

elapsed_time = toc;
fprintf('>>> Simulation terminée en %.2f secondes\n', elapsed_time);

%% Sauvegarde des résultats
results.t = params.t;
results.eta = eta_history;
results.nu = nu_history;
results.tau = tau_history;
results.sim_type = sim_type;

save('simulation_results.mat', 'results');
fprintf('>>> Résultats sauvegardés dans simulation_results.mat\n');

%% Appel du script de visualisation
fprintf('>>> Génération des graphiques...\n');
run('Plotting.m');

fprintf('\n>>> Simulation complète !\n');
