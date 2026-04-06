# 🌊 Simulation du Véhicule Sous-Marin Autonome Sparus AUV

[![MATLAB](https://img.shields.io/badge/MATLAB-R2023b-orange)](https://www.mathworks.com/)
[![License](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![University](https://img.shields.io/badge/University-Toulon-red)](https://www.univ-tln.fr/)

Ce dépôt contient la modélisation, la simulation et les stratégies de contrôle du véhicule sous-marin autonome **Sparus AUV**. Ce projet a été développé dans le cadre du cours **Robotique Sous-Marine, Modélisation et Contrôle** à l'Université de Toulon.

![Sparus AUV](docs/sparus_auv.png)

---

## 📋 Table des Matières

- [Caractéristiques Principales](#-caractéristiques-principales)
- [Modélisation Dynamique](#-modélisation-dynamique)
- [Simulations](#-simulations)
- [Stratégies de Contrôle](#-stratégies-de-contrôle)
- [Installation](#-installation)
- [Utilisation](#-utilisation)
- [Structure du Projet](#-structure-du-projet)
- [Résultats](#-résultats)
- [Auteur](#-auteur)
- [Remerciements](#-remerciements)

---

## 🎯 Caractéristiques Principales

### Modélisation Dynamique
- Calcul de la **matrice de masse réelle** et de la **matrice de masse ajoutée**, intégrant les effets hydrodynamiques
- Dérivation des **matrices de traînée** pour les différents composants du véhicule :
  - Corps principal
  - Propulseurs
  - Antenne
- Analyse des contributions des termes matriciels à la dynamique du véhicule

### Simulations
- Expériences pour valider le modèle dynamique de l'AUV :
  - **Mouvement de cavalement** (surge - mouvement avant)
  - **Mouvement de pilonnement** (heave - mouvement vertical)
  - **Mouvement de lacet** (yaw - rotation)
- Visualisation de :
  - Vitesses linéaires et angulaires
  - Positions et accélérations
- Analyse d'impact :
  - Coefficients de la matrice de masse
  - Forces de traînée

### Stratégies de Contrôle
- Exploration des effets de couplage entre mouvements de translation et de rotation
- Développement d'approches pour améliorer la stabilité et la précision

---

## 🔬 Modélisation Dynamique

### Fondements Théoriques

Application des théories hydrodynamiques :
- **Théorie des Corps Élancés** (Slender Body Theory)
- **Facteurs k de Lamb**

### Équations du Mouvement

Le modèle dynamique du Sparus AUV est basé sur les équations de Newton-Euler :

```
M * v̇ + C(v) * v + D(v) * v + g(η) = τ
```

Où :
- `M` : Matrice de masse (masse réelle + masse ajoutée)
- `C(v)` : Matrice de Coriolis et forces centripètes
- `D(v)` : Matrice de traînée hydrodynamique
- `g(η)` : Vecteur des forces gravitationnelles et de flottabilité
- `τ` : Vecteur des forces et moments des propulseurs

---

## 🖥️ Simulations

### Techniques de Simulation

- Simulations réalisées pour évaluer la réponse de l'AUV sous :
  - Forces de propulsion ajustées
  - Coefficients de traînée modifiés
  - Accélérations et vitesses imposées
- Validation par comparaison avec les prédictions théoriques

### Scénarios Testés

| Scénario | Description | Durée |
|----------|-------------|-------|
| Surge Test | Mouvement linéaire avant | 60s |
| Heave Test | Mouvement vertical (plongée/remontée) | 45s |
| Yaw Test | Rotation sur l'axe vertical | 30s |
| Combined | Trajectoire 3D complexe | 120s |

---

## 🎮 Stratégies de Contrôle

### Contrôleur PID
- Régulation de la profondeur
- Contrôle du cap
- Stabilisation de la vitesse

### Contrôle Optimal LQR
- Minimisation de l'énergie consommée
- Trajectoires optimales

---

## 🚀 Installation

### Prérequis

- MATLAB R2021b ou supérieur
- Simulink
- Control System Toolbox

### Cloner le Dépôt

```bash
git clone https://github.com/AnasBouguettaya/Sparus-AUV-Simulation.git
cd Sparus-AUV-Simulation
```

---

## 📖 Utilisation

1. Ouvrir MATLAB et naviguer vers le dossier du projet

2. Exécuter le script d'initialisation :
```matlab
run('Simulation/init_parameters.m')
```

3. Lancer la simulation :
```matlab
run('Simulation/main_simulation.m')
```

4. Visualiser les résultats :
```matlab
run('Simulation/Plotting.m')
```

---

## 📁 Structure du Projet

```
Sparus-AUV-Simulation/
├── README.md                 # Documentation principale
├── LICENSE                   # Licence MIT
├── Simulation/
│   ├── init_parameters.m    # Initialisation des paramètres
│   ├── main_simulation.m    # Script principal de simulation
│   ├── dynamics_model.m     # Modèle dynamique de l'AUV
│   ├── controller.m         # Stratégies de contrôle
│   ├── Plotting.m           # Génération des graphiques
│   └── sparus_model.slx     # Modèle Simulink
├── Plots/
│   ├── surge_response.png   # Résultats mouvement surge
│   ├── heave_response.png   # Résultats mouvement heave
│   └── yaw_response.png     # Résultats mouvement yaw
├── docs/
│   ├── sparus_auv.png       # Image de l'AUV
│   └── report.pdf           # Rapport technique
└── slprj/                    # Fichiers générés Simulink
```

---

## 📊 Résultats

### Réponse en Cavalement (Surge)
![Surge Response](Plots/surge_response.png)

### Réponse en Pilonnement (Heave)
![Heave Response](Plots/heave_response.png)

### Réponse en Lacet (Yaw)
![Yaw Response](Plots/yaw_response.png)

---

## 🌍 Applications

Ce projet fournit un cadre pour la conception et le contrôle de robots sous-marins utilisés dans des tâches telles que :

- 🔍 Exploration marine
- 🌡️ Surveillance environnementale
- 🔧 Intervention sous-marine
- 📡 Inspection d'infrastructures offshore

---

## 👨‍💻 Auteur

**Anas Bouguettaya**

- 🎓 Master Robotique et Intelligence Artificielle - Université de Toulon
- 🎓 Diplôme d'Ingénieur en Automatique - ESSAT Tlemcen
- 📧 Email: anesbouguettaya13@gmail.com
- 💼 LinkedIn: [linkedin.com/in/anas-bouguettaya](https://linkedin.com/in/anas-bouguettaya)
- 🐙 GitHub: [github.com/AnasBouguettaya](https://github.com/AnasBouguettaya)

### Encadrant :
- **Dr. Mathieu Richier** - Université de Toulon

---

## 🙏 Remerciements

Ce projet a été réalisé dans le cadre du cours "Robotique Sous-Marine, Modélisation et Contrôle" à l'Université de Toulon, dans le but d'approfondir les connaissances en dynamique et contrôle des véhicules sous-marins.

Remerciements particuliers à :
- Dr. Mathieu Richier pour son encadrement et ses conseils
- L'équipe du laboratoire COSMER de l'Université de Toulon
- La communauté open-source pour les outils et ressources

---

## 📄 Licence

Ce projet est sous licence MIT - voir le fichier [LICENSE](LICENSE) pour plus de détails.

---

## 📚 Références

1. Fossen, T. I. (2011). *Handbook of Marine Craft Hydrodynamics and Motion Control*. John Wiley & Sons.
2. IQUA Robotics. (2023). *Sparus II AUV Technical Specifications*.
3. Newman, J. N. (1977). *Marine Hydrodynamics*. MIT Press.

---

⭐ **Si ce projet vous a été utile, n'hésitez pas à lui donner une étoile !**
