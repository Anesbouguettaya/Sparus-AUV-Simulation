%% ========================================================================
%  SPARUS AUV - STRATÉGIES DE CONTRÔLE
%  Projet: Simulation du Véhicule Sous-Marin Autonome Sparus AUV
%  Auteur: Anas Bouguettaya
%  Université de Toulon - Master Robotique et Intelligence Artificielle
%  Date: 2024
%  ========================================================================

function tau = controller(eta, nu, eta_ref, nu_ref, params, ctrl_type)
    %% CONTROLLER - Calcule les commandes pour le Sparus AUV
    %
    % Entrées:
    %   eta      - Vecteur position actuel [x, y, z, phi, theta, psi]' (6x1)
    %   nu       - Vecteur vitesse actuel [u, v, w, p, q, r]' (6x1)
    %   eta_ref  - Vecteur position de référence (6x1)
    %   nu_ref   - Vecteur vitesse de référence (6x1)
    %   params   - Structure des paramètres
    %   ctrl_type - Type de contrôleur ('PID', 'LQR', 'SMC')
    %
    % Sortie:
    %   tau - Vecteur des forces/moments de commande (6x1)
    %
    % Auteur: Anas Bouguettaya
    % Date: 2024
    
    switch ctrl_type
        case 'PID'
            tau = pid_controller(eta, nu, eta_ref, nu_ref, params);
        case 'LQR'
            tau = lqr_controller(eta, nu, eta_ref, nu_ref, params);
        case 'SMC'
            tau = smc_controller(eta, nu, eta_ref, nu_ref, params);
        otherwise
            error('Type de contrôleur non reconnu: %s', ctrl_type);
    end
end

%% Contrôleur PID
function tau = pid_controller(eta, nu, eta_ref, nu_ref, params)
    % Gains PID (à ajuster selon les performances souhaitées)
    Kp = diag([100, 50, 50, 10, 10, 30]);
    Ki = diag([10, 5, 5, 1, 1, 2]);
    Kd = diag([50, 20, 20, 5, 5, 10]);
    
    % Erreurs
    e = eta_ref - eta;
    e_dot = nu_ref - nu;
    
    % Normalisation des angles
    e(4) = atan2(sin(e(4)), cos(e(4)));
    e(5) = atan2(sin(e(5)), cos(e(5)));
    e(6) = atan2(sin(e(6)), cos(e(6)));
    
    % Variables persistantes pour l'intégration
    persistent e_int;
    if isempty(e_int)
        e_int = zeros(6,1);
    end
    
    % Intégration avec anti-windup
    e_int = e_int + e * params.dt;
    e_int = max(min(e_int, 10), -10);  % Saturation
    
    % Commande PID
    tau = Kp * e + Ki * e_int + Kd * e_dot;
    
    % Saturation des commandes
    tau_max = [100; 50; 50; 20; 20; 30];
    tau = max(min(tau, tau_max), -tau_max);
end

%% Contrôleur LQR (Linear Quadratic Regulator)
function tau = lqr_controller(eta, nu, eta_ref, nu_ref, params)
    % Linéarisation autour du point d'équilibre
    % Modèle: x_dot = A*x + B*u
    
    % État augmenté
    x = [eta; nu];
    x_ref = [eta_ref; nu_ref];
    e = x - x_ref;
    
    % Matrices du système linéarisé (approximation)
    M = params.M;
    D = params.D_linear;
    
    A = [zeros(6,6), eye(6);
         zeros(6,6), -M\D];
    
    B = [zeros(6,6);
         inv(M)];
    
    % Matrices de pondération LQR
    Q = diag([100, 100, 200, 10, 10, 50, 50, 50, 100, 5, 5, 20]);
    R = diag([1, 1, 1, 0.5, 0.5, 0.5]);
    
    % Calcul du gain LQR
    try
        K = lqr(A, B, Q, R);
    catch
        % Si lqr échoue, utiliser des gains fixes
        K = [diag([10, 10, 15, 2, 2, 5]), diag([50, 50, 80, 10, 10, 20])];
    end
    
    % Commande
    tau = -K * e;
    
    % Saturation
    tau_max = [100; 50; 50; 20; 20; 30];
    tau = max(min(tau, tau_max), -tau_max);
end

%% Contrôleur par Mode Glissant (Sliding Mode Control)
function tau = smc_controller(eta, nu, eta_ref, nu_ref, params)
    % Paramètres du SMC
    lambda = diag([2, 2, 3, 1, 1, 2]);  % Pente de la surface de glissement
    k_smc = diag([50, 30, 40, 10, 10, 20]);  % Gain de commutation
    phi = 0.1;  % Couche limite pour éviter le chattering
    
    % Erreurs
    e = eta_ref - eta;
    e_dot = nu_ref - nu;
    
    % Normalisation des angles
    e(4:6) = atan2(sin(e(4:6)), cos(e(4:6)));
    
    % Surface de glissement
    s = e_dot + lambda * e;
    
    % Fonction de saturation (évite le chattering)
    sat_s = zeros(6,1);
    for i = 1:6
        if abs(s(i)) > phi
            sat_s(i) = sign(s(i));
        else
            sat_s(i) = s(i) / phi;
        end
    end
    
    % Commande équivalente + commande de commutation
    M = params.M;
    D = params.D_linear;
    
    tau_eq = M * (lambda * e_dot) + D * nu;
    tau_sw = k_smc * sat_s;
    
    tau = tau_eq + tau_sw;
    
    % Saturation
    tau_max = [100; 50; 50; 20; 20; 30];
    tau = max(min(tau, tau_max), -tau_max);
end
