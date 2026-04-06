%% ========================================================================
%  SPARUS AUV - GÉNÉRATION DES GRAPHIQUES
%  Projet: Simulation du Véhicule Sous-Marin Autonome Sparus AUV
%  Auteur: Anas Bouguettaya
%  Université de Toulon - Master Robotique et Intelligence Artificielle
%  Date: 2024
%  ========================================================================

%% Chargement des résultats
if ~exist('results', 'var')
    load('simulation_results.mat');
end

t = results.t;
eta = results.eta;
nu = results.nu;
tau = results.tau;
sim_type = results.sim_type;

fprintf('>>> Génération des graphiques pour la simulation: %s\n', sim_type);

%% Configuration des graphiques
set(0, 'DefaultAxesFontSize', 10);
set(0, 'DefaultLineLineWidth', 1.5);
colors = lines(6);

%% Figure 1: Positions
figure('Name', 'Positions du Sparus AUV', 'Position', [100, 100, 1200, 800]);

subplot(2,3,1);
plot(t, eta(1,:), 'Color', colors(1,:));
xlabel('Temps [s]');
ylabel('x [m]');
title('Position X (Surge)');
grid on;

subplot(2,3,2);
plot(t, eta(2,:), 'Color', colors(2,:));
xlabel('Temps [s]');
ylabel('y [m]');
title('Position Y (Sway)');
grid on;

subplot(2,3,3);
plot(t, eta(3,:), 'Color', colors(3,:));
xlabel('Temps [s]');
ylabel('z [m]');
title('Profondeur Z (Heave)');
grid on;

subplot(2,3,4);
plot(t, rad2deg(eta(4,:)), 'Color', colors(4,:));
xlabel('Temps [s]');
ylabel('\phi [°]');
title('Angle Roll');
grid on;

subplot(2,3,5);
plot(t, rad2deg(eta(5,:)), 'Color', colors(5,:));
xlabel('Temps [s]');
ylabel('\theta [°]');
title('Angle Pitch');
grid on;

subplot(2,3,6);
plot(t, rad2deg(eta(6,:)), 'Color', colors(6,:));
xlabel('Temps [s]');
ylabel('\psi [°]');
title('Angle Yaw (Cap)');
grid on;

sgtitle(sprintf('Positions - Simulation %s | Auteur: Anas Bouguettaya', sim_type), 'FontWeight', 'bold');

%% Figure 2: Vitesses
figure('Name', 'Vitesses du Sparus AUV', 'Position', [150, 150, 1200, 800]);

subplot(2,3,1);
plot(t, nu(1,:), 'Color', colors(1,:));
xlabel('Temps [s]');
ylabel('u [m/s]');
title('Vitesse Surge');
grid on;

subplot(2,3,2);
plot(t, nu(2,:), 'Color', colors(2,:));
xlabel('Temps [s]');
ylabel('v [m/s]');
title('Vitesse Sway');
grid on;

subplot(2,3,3);
plot(t, nu(3,:), 'Color', colors(3,:));
xlabel('Temps [s]');
ylabel('w [m/s]');
title('Vitesse Heave');
grid on;

subplot(2,3,4);
plot(t, rad2deg(nu(4,:)), 'Color', colors(4,:));
xlabel('Temps [s]');
ylabel('p [°/s]');
title('Vitesse Roll');
grid on;

subplot(2,3,5);
plot(t, rad2deg(nu(5,:)), 'Color', colors(5,:));
xlabel('Temps [s]');
ylabel('q [°/s]');
title('Vitesse Pitch');
grid on;

subplot(2,3,6);
plot(t, rad2deg(nu(6,:)), 'Color', colors(6,:));
xlabel('Temps [s]');
ylabel('r [°/s]');
title('Vitesse Yaw');
grid on;

sgtitle(sprintf('Vitesses - Simulation %s | Auteur: Anas Bouguettaya', sim_type), 'FontWeight', 'bold');

%% Figure 3: Commandes
figure('Name', 'Commandes du Sparus AUV', 'Position', [200, 200, 1200, 600]);

subplot(2,3,1);
plot(t, tau(1,:), 'Color', colors(1,:));
xlabel('Temps [s]');
ylabel('\tau_X [N]');
title('Force Surge');
grid on;

subplot(2,3,2);
plot(t, tau(2,:), 'Color', colors(2,:));
xlabel('Temps [s]');
ylabel('\tau_Y [N]');
title('Force Sway');
grid on;

subplot(2,3,3);
plot(t, tau(3,:), 'Color', colors(3,:));
xlabel('Temps [s]');
ylabel('\tau_Z [N]');
title('Force Heave');
grid on;

subplot(2,3,4);
plot(t, tau(4,:), 'Color', colors(4,:));
xlabel('Temps [s]');
ylabel('\tau_K [N.m]');
title('Moment Roll');
grid on;

subplot(2,3,5);
plot(t, tau(5,:), 'Color', colors(5,:));
xlabel('Temps [s]');
ylabel('\tau_M [N.m]');
title('Moment Pitch');
grid on;

subplot(2,3,6);
plot(t, tau(6,:), 'Color', colors(6,:));
xlabel('Temps [s]');
ylabel('\tau_N [N.m]');
title('Moment Yaw');
grid on;

sgtitle(sprintf('Commandes - Simulation %s | Auteur: Anas Bouguettaya', sim_type), 'FontWeight', 'bold');

%% Figure 4: Trajectoire 3D
figure('Name', 'Trajectoire 3D du Sparus AUV', 'Position', [250, 250, 800, 600]);

plot3(eta(1,:), eta(2,:), eta(3,:), 'b-', 'LineWidth', 2);
hold on;
plot3(eta(1,1), eta(2,1), eta(3,1), 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot3(eta(1,end), eta(2,end), eta(3,end), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
hold off;

xlabel('X [m]');
ylabel('Y [m]');
zlabel('Z [m]');
title(sprintf('Trajectoire 3D - %s | Auteur: Anas Bouguettaya', sim_type));
legend('Trajectoire', 'Départ', 'Arrivée', 'Location', 'best');
grid on;
axis equal;
view(45, 30);

%% Figure 5: Trajectoire XY (vue de dessus)
figure('Name', 'Trajectoire XY du Sparus AUV', 'Position', [300, 300, 600, 600]);

plot(eta(1,:), eta(2,:), 'b-', 'LineWidth', 2);
hold on;
plot(eta(1,1), eta(2,1), 'go', 'MarkerSize', 12, 'MarkerFaceColor', 'g');
plot(eta(1,end), eta(2,end), 'ro', 'MarkerSize', 12, 'MarkerFaceColor', 'r');

% Affichage de l'orientation à intervalles réguliers
step = round(length(t)/20);
for i = 1:step:length(t)
    quiver(eta(1,i), eta(2,i), 0.5*cos(eta(6,i)), 0.5*sin(eta(6,i)), ...
           'k', 'MaxHeadSize', 0.5, 'LineWidth', 1);
end
hold off;

xlabel('X [m]');
ylabel('Y [m]');
title(sprintf('Trajectoire XY (Vue de dessus) | Auteur: Anas Bouguettaya'));
legend('Trajectoire', 'Départ', 'Arrivée', 'Location', 'best');
grid on;
axis equal;

%% Sauvegarde des figures
fprintf('>>> Sauvegarde des graphiques...\n');

% Créer le dossier Plots s'il n'existe pas
if ~exist('../Plots', 'dir')
    mkdir('../Plots');
end

saveas(1, sprintf('../Plots/%s_positions.png', sim_type));
saveas(2, sprintf('../Plots/%s_velocities.png', sim_type));
saveas(3, sprintf('../Plots/%s_commands.png', sim_type));
saveas(4, sprintf('../Plots/%s_trajectory_3d.png', sim_type));
saveas(5, sprintf('../Plots/%s_trajectory_xy.png', sim_type));

fprintf('>>> Graphiques sauvegardés dans le dossier Plots/\n');
