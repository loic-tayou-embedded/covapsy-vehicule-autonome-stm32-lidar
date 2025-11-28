# Véhicule autonome CoVAPSy – STM32 + LiDAR 360°

Projet de 5ᵉ année de cycle ingénieur (Polytech Paris-Saclay), réalisé en groupe dans le cadre
de la course **CoVAPSy** organisée à l’ENS Paris-Saclay : développement du firmware
d’un **véhicule autonome** basé sur un microcontrôleur **STM32** et un **LiDAR 360° SLAMTEC A2M12**.

L’objectif est de permettre au véhicule de se déplacer de façon autonome sur un circuit
en exploitant les mesures LiDAR et en commandant la propulsion et la direction par PWM.

---

## 🎯 Objectifs du projet

- Intégrer un **LiDAR 360° SLAMTEC A2M12** à bord du véhicule :
  - pilotage du moteur du LiDAR via PWM,
  - communication UART entre le LiDAR et le STM32,
  - utilisation du **DMA** pour la réception continue des trames.
- Piloter la **propulsion** et la **direction** du véhicule :
  - génération des signaux PWM pour l’ESC (vitesse) et le servo (direction),
  - conversion vitesse / angle ↔ largeur d’impulsion en microsecondes.
- Fournir une base logicielle robuste pour la **navigation autonome** :
  - initialisation fiable du LiDAR,
  - fonctions de contrôle de vitesse / rotation,
  - algorithmes de décision (évitemment d’obstacles, stratégie de course, etc.).

---

## 🧱 Architecture globale

### Plateforme matérielle

- Carte véhicule du projet **CoVAPSy** (ENS Paris-Saclay),
- Microcontrôleur **NUCLEO-L432KC (STM32)** (firmware généré avec STM32CubeMX / HAL),
- LiDAR **SLAMTEC A2M12** (360°, interface UART + alimentation moteur par PWM),
- Propulsion :
  - ESC (variateur) commandé par PWM,
- Direction :
  - servo de direction commandé par PWM,
- Interfaces :
  - UART1 pour le LiDAR,
  - TIM1 / TIM2 pour les PWM moteurs / LiDAR,
  - DMA1 pour la réception UART du flux LiDAR.

---

## 🧩 Modules principaux du firmware

### 1. Pilote LiDAR – `CoVAPSy_Lidar.c`

Ce module gère l’initialisation et le démarrage du **LiDAR SLAMTEC A2M12**.

Fonctionnalités :

- **Contrôle du moteur du LiDAR par PWM** (via `TIM2_CH2`) :
  - arrêt propre du moteur (PWM à 0, délai de sécurité),
  - redémarrage avec un rapport cyclique adapté,
  - temporisations pour laisser le temps au LiDAR de se stabiliser.

- **Configuration de la réception UART + DMA** :
  - démarrage d’une réception DMA sur `USART1` avec un buffer dédié :
    ```c
    HAL_UART_Receive_DMA(&huart1, active_buffer, BUFFER_SIZE_FIRST_TOUR);
    ```
  - activation de l’interruption de fin de transfert DMA :
    ```c
    __HAL_DMA_ENABLE_IT(huart1.hdmarx, DMA_IT_TC);
    ```

- **Commande du LiDAR par trames série** :
  - envoi des commandes `START_SCAN` et `STOP_SCAN` selon le protocole SLAMTEC :
    ```c
    uint8_t packet_CMD_START_SCAN[2] = { 0xA5, 0x20 };
    uint8_t packet_CMD_STOP_SCAN[2]  = { 0xA5, 0x25 };

    HAL_UART_Transmit(&huart1, packet_CMD_STOP_SCAN,  2, 100);
    HAL_Delay(300);
    HAL_UART_Transmit(&huart1, packet_CMD_START_SCAN, 2, 100);
    ```

- Gestion d’un **redémarrage propre** :
  - stop LiDAR + délai,
  - restart PWM moteur,
  - relance du `START_SCAN` après initialisation du DMA.

### 2. Contrôle des moteurs – CoVAPSy_moteurs.c

Ce module regroupe les fonctions de pilotage de la propulsion et de la direction
du véhicule CoVAPSy à l’aide du timer TIM1 en mode PWM.

  - Initialisation des PWM (`Propulsion_init` et `Direction_init`).
  - Commande de la vitesse (en m/s → PWM) :
		- conversion d’une consigne de vitesse vitesse_m_s en largeur d’impulsion
		  en microsecondes pour l’ESC,

  - prise en compte :
		- du point mort (neutre),
		- des limites de vitesse (V_MAX_HARD),
		- des variations de largeur d’impulsion entre marche avant / marche arrière.

### 3. Fichiers STM32Cube HAL

Les fichiers générés par STM32CubeMX (dma.c, gpio.c, tim.c, usart.c, etc.)
fournissent la configuration bas niveau :

	- dma.c   : configuration de DMA1_Channel5 pour l’UART RX (LiDAR),
	- usart.c : configuration de USART1 (vitesse, 8N1, etc.),
	- tim.c   : configuration des timers utilisés :
		- TIM1 pour les PWM propulsion / direction,
		- TIM2 pour le PWM moteur du LiDAR,
	- gpio.c  : configuration des pins associées (UART, PWM, alimentation, etc.).

Le code spécifique au projet (LiDAR + moteurs) vient se greffer sur cette base HAL.

### 🧠 Logique de haut niveau (navigation)

La logique de navigation autonome (stratégie de course CoVAPSy) s’appuie sur :

	- les mesures LiDAR reçues en continu via UART + DMA,
	- les fonctions de commande de la propulsion et de la direction.

Elle est implémentée dans le fichier main.c qui :
	- Initialise le système (HAL, timers, DMA, UART, moteurs, LiDAR),
	- Boucle en :
		- lisant les données LiDAR décodées,
		- détectant les obstacles / couloirs libres en fonction des secteurs angulaires,
		- appliquant une stratégie simple (ex. suivre la trajectoire, éviter un mur, reculer, tourner, etc.),

Cette partie dépend fortement du scénario de course et du simulateur Webots
utilisé en complément pour tester les algorithmes. Elle n’est pas détaillée ici.

### 🔬 Ce que j’ai réalisé dans ce projet

	- Intégration du LiDAR SLAMTEC A2M12 sur STM32 :
		- configuration de l’UART + DMA pour la réception continue du flux LiDAR,
		- séquence d’initialisation fiable (arrêt / redémarrage moteur, commande STOP/START scan),
		- mise en place de la PWM pour le moteur du LiDAR (TIM2).
	- Pilote de commande moteur / direction :
		- initialisation des PWM de propulsion et de direction (TIM1),
		- conversion vitesse en m/s → largeur d’impulsion PWM pour l’ESC,
		- gestion du point mort, des limites de vitesse et d’une manœuvre de recul standard.
	- Intégration dans le firmware STM32Cube :
		- utilisation des fichiers générés (dma.c, tim.c, usart.c, gpio.c),
		- ajout des modules spécifiques CoVAPSy_Lidar.c et CoVAPSy_moteurs.c,
		- développement de fonctions pour la navigation autonome (appelées depuis main()).
	- test de l'algorithme de navigation sur Webots

🛠 Outils & environnement

	- STM32CubeMX / STM32CubeIDE pour la génération du projet et la configuration HAL,
	- HAL STM32 pour la gestion UART, DMA, TIM, GPIO,
	- SLAMTEC A2M12 (documentation constructeur) pour le protocole LiDAR,
	- Outils de debug (Live Expressions).

### 📂 Organisation du dépôt

```text
Projet_Course_Voitures_Autonome
	Core/
		Inc/
			CoVAPSy_Lidar.h
			CoVAPSy_moteurs.h
		...
		Src/
			main.c               # Logique de navigation
			CoVAPSy_Lidar.c      # Pilote LiDAR (PWM moteur + UART DMA + commandes START/STOP)
			CoVAPSy_moteurs.c    # Pilote propulsion / direction (PWM TIM1)
			dma.c
			gpio.c
			tim.c
			usart.c
		...
Simulateur_CoVAPSy_Webots2023b_Base  # Pojet Webots pour la simulation intégralement fourni par le comité d'organisation de CoVAPSy pour nous permettre de tester nos algorithmes.
Piste_CoVAPSy_2023b.mp4              # Vidéo de démo sur le simulateur Webots


Projet réalisé en groupe dans le cadre de la course CoVAPSy – ce dépôt se concentre
sur la partie firmware que j’ai personnellement développée (LiDAR + moteurs sur STM32 + stratégie de navigation).
