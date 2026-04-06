%% ========================================================================
%  SPARUS AUV - MODÈLE DYNAMIQUE
%  Projet: Simulation du Véhicule Sous-Marin Autonome Sparus AUV
%  Auteur: Anas Bouguettaya
%  Université de Toulon - Master Robotique et Intelligence Artificielle
%  Date: 2024
%  ========================================================================

function [nu_dot, eta_dot] = dynamics_model(nu, eta, tau, params)
    %% DYNAMICS_MODEL - Calcule les dérivées des états du Sparus AUV
    %
    % Entrées:
    %   nu    - Vecteur vitesse [u, v, w, p, q, r]' (6x1)
    %   eta   - Vecteur position [x, y, z, phi, theta, psi]' (6x1)
    %   tau   - Vecteur des forces/moments [X, Y, Z, K, M, N]' (6x1)
    %   params - Structure des paramètres du véhicule
    %
    % Sorties:
    %   nu_dot  - Dérivée du vecteur vitesse (6x1)
    %   eta_dot - Dérivée du vecteur position (6x1)
    %
    % Auteur: Anas Bouguettaya
    % Date: 2024
    
    %% Extraction des états
    u = nu(1);  % Vitesse surge
    v = nu(2);  % Vitesse sway
    w = nu(3);  % Vitesse heave
    p = nu(4);  % Vitesse roll
    q = nu(5);  % Vitesse pitch
    r = nu(6);  % Vitesse yaw
    
    phi = eta(4);    % Angle roll
    theta = eta(5);  % Angle pitch
    psi = eta(6);    % Angle yaw
    
    %% Paramètres du véhicule
    m = params.m;
    M = params.M;
    
    %% Matrice de Coriolis et forces centripètes
    % C(nu) pour un véhicule sous-marin
    C = compute_coriolis_matrix(nu, params);
    
    %% Matrice de traînée hydrodynamique
    % D(nu) = D_linear + D_quadratic(nu)
    D = compute_damping_matrix(nu, params);
    
    %% Vecteur de gravité et flottabilité
    g_vec = compute_restoring_forces(eta, params);
    
    %% Équation du mouvement: M * nu_dot + C(nu)*nu + D(nu)*nu + g(eta) = tau
    % => nu_dot = M^(-1) * (tau - C(nu)*nu - D(nu)*nu - g(eta))
    nu_dot = M \ (tau - C*nu - D*nu - g_vec);
    
    %% Matrice de transformation cinématique
    J = compute_jacobian(eta);
    
    %% Dérivée de la position
    eta_dot = J * nu;
    
end

%% Fonction: Matrice de Coriolis
function C = compute_coriolis_matrix(nu, params)
    % Calcul simplifié de la matrice de Coriolis
    m = params.m;
    
    u = nu(1); v = nu(2); w = nu(3);
    p = nu(4); q = nu(5); r = nu(6);
    
    % Matrice de Coriolis (approximation)
    C = zeros(6,6);
    C(1,5) = m*w;
    C(1,6) = -m*v;
    C(2,4) = -m*w;
    C(2,6) = m*u;
    C(3,4) = m*v;
    C(3,5) = -m*u;
    C(4,2) = m*w;
    C(4,3) = -m*v;
    C(5,1) = -m*w;
    C(5,3) = m*u;
    C(6,1) = m*v;
    C(6,2) = -m*u;
end

%% Fonction: Matrice de traînée
function D = compute_damping_matrix(nu, params)
    % Matrice de traînée linéaire + quadratique
    D_linear = params.D_linear;
    
    % Coefficients quadratiques
    Xuu = -10; Yvv = -50; Zww = -50;
    Kpp = -0.5; Mqq = -10; Nrr = -10;
    
    % Traînée quadratique
    D_quad = diag([-Xuu*abs(nu(1)), -Yvv*abs(nu(2)), -Zww*abs(nu(3)), ...
                   -Kpp*abs(nu(4)), -Mqq*abs(nu(5)), -Nrr*abs(nu(6))]);
    
    D = D_linear + D_quad;
end

%% Fonction: Forces de rappel (gravité et flottabilité)
function g = compute_restoring_forces(eta, params)
    % Forces et moments dus à la gravité et à la flottabilité
    phi = eta(4);
    theta = eta(5);
    
    W = params.m * 9.81;  % Poids
    B = W * 1.02;         % Flottabilité (légèrement positif)
    
    % Centre de gravité et de flottabilité
    zg = 0.02;  % Position verticale du CG
    zb = 0;     % Position verticale du CB
    
    g = zeros(6,1);
    g(3) = (W - B) * cos(theta) * cos(phi);
    g(4) = -(zg*W - zb*B) * cos(theta) * sin(phi);
    g(5) = -(zg*W - zb*B) * sin(theta);
end

%% Fonction: Matrice Jacobienne de transformation
function J = compute_jacobian(eta)
    phi = eta(4);
    theta = eta(5);
    psi = eta(6);
    
    % Matrice de rotation
    R = [
        cos(psi)*cos(theta), cos(psi)*sin(theta)*sin(phi)-sin(psi)*cos(phi), cos(psi)*sin(theta)*cos(phi)+sin(psi)*sin(phi);
        sin(psi)*cos(theta), sin(psi)*sin(theta)*sin(phi)+cos(psi)*cos(phi), sin(psi)*sin(theta)*cos(phi)-cos(psi)*sin(phi);
        -sin(theta),         cos(theta)*sin(phi),                            cos(theta)*cos(phi)
    ];
    
    % Matrice de transformation des vitesses angulaires
    T = [
        1, sin(phi)*tan(theta),  cos(phi)*tan(theta);
        0, cos(phi),            -sin(phi);
        0, sin(phi)/cos(theta),  cos(phi)/cos(theta)
    ];
    
    J = blkdiag(R, T);
end
