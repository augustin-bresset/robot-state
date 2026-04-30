# Cahier des Charges : Système d'Analyse d'État Robotique Universel

## 1. Vision du Projet

Développer une bibliothèque logicielle modulaire permettant de calculer des indicateurs de performance et de diagnostic (glissement, écarts de commande, analyse vibratoire) à partir de données brutes ou transformées. Ce système doit fonctionner comme un "cerveau analytique" indépendant, capable d'être intégré sans effort dans ROS 1 comme ROS 2 voir autre ou sans.

## 2. Objectifs Principaux

Modularité Totale : Chaque type de calcul (canal) doit être un module indépendant.

Agnosticisme Middleware : Le moteur de calcul ne doit avoir aucune dépendance envers ROS (1 ou 2).

Extensibilité Dynamique : Permettre l'ajout, l'activation ou la désactivation de modules de calcul via configuration (YAML/Paramètres) sans modifier le noyau.

Ordonnancement Automatique : Gérer les dépendances de données entre modules (ex: le calcul B utilise le résultat du calcul A) sans intervention manuelle du développeur sur l'ordre d'exécution.

## 3. Contraintes Techniques
#### A. Portabilité et Coût de Migration

Isolation du Core : La logique métier utilise exclusivement la STL C++ et Eigen. Pas de GPU — les données intrinsèques robot (IMU, encodeurs, commandes) sont des vecteurs de quelques dizaines de scalaires pour lesquels l'overhead CUDA serait contre-productif.

Abstraction des messages : Les types de données ROS (messages) sont convertis en structures internes simples dès l'entrée dans le système.

Wrapper Minimal : Le passage de ROS 1 à ROS 2 doit se limiter à la réécriture de la couche de transport (souscriptions/publications), représentant moins de 5% du code total.

Le cout computationnel doit etre quasiment inexistant entre ce projet et un projet ros pure. (Que ce soit ros 1 ou 2).

#### B. Gestion des Données

Format de données hétérogène : Capacité à manipuler des scalaires (vitesse), des vecteurs (IMU), et des structures complexes (nuages de points PCL).

Blackboard Pattern : Utilisation d'un espace de stockage partagé (Data Pool) où les modules lisent leurs entrées et écrivent leurs sorties.

On synchronisera les données en considérant a un fichier timestamps dédié ou bien si il n'est pas renseigné considéré une fréquence et un off-set fixe indiqué dans la config. 

#### C. Testabilité

Mode "Offline" : Possibilité d'exécuter la pipeline sur des jeux de données enregistrés (CSV, Logs) sans simulateur ni middleware actif.

### 4. Difficultés Identifiées

Synchronisation Temporelle : Aligner des données provenant de capteurs ayant des fréquences différentes (IMU vs LiDAR) dans un environnement agnostique.

Gestion des Transformations (TF) : Extraire la logique géométrique (position des roues) du système TF de ROS pour la rendre utilisable par le moteur pur.

Typage Dynamique : Maintenir une sécurité de typage en C++ tout en utilisant un "Data Pool" flexible pour le passage de données entre plugins.

### 5. Architecture Cible : "Pipeline de Plugins sur Blackboard"

Couche d'Interface (Wrappers) : Adaptateurs spécifiques (ROS1 Node, ROS2 Node, Unit Test App).

Moteur de Pipeline (Manager) : Charge les plugins, résout l'ordre d'exécution et gère le cycle de calcul.

Le Blackboard (DataPool) : Conteneur centralisé des données d'état du robot à l'instant t.

Les Analyseurs (Plugins) : Briques de calcul unitaires (ex: SlipAnalyzer, ImuMonitor, CloudAnnotator).