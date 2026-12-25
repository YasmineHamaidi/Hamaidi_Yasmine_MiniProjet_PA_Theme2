# Mini-projet Programmation Avancée — Thème 2
## Navigation intelligente d'un robot (Niveau 3)

**Étudiante :** Hamaidi Yasmine  
**Module :** Programmation Avancée — Master 1 ASR  
**Université :** Université Abderrahmane Mira — Béjaïa

---

## Description
Application en Python (Tkinter) permettant à un robot de trouver un chemin dans une grille 60×60 avec des obstacles fixes et dynamiques, sous une contrainte de temps configurable.

## Contenu
- `source/gloutonne_v4.py` : code source
- `Robot_Navigation.exe` : exécutable Windows
- `PA.pdf` : rapport technique

## Lancer le projet
- **Exécutable :** double-cliquer sur `Robot_Navigation.exe`
- **Code source :** `python source/gloutonne_v4.py`

## Boutons principaux
- **GENERATE MAP** : nouvelle grille aléatoire
- **RUN ALGO (Distance Map)** : algorithme BFS inversé + descente gloutonne
- **RUN ALGO (Pure Random)** : algorithme aléatoire (comparatif)
- **Time limit (ms)** : limite de temps de calcul
- **Dynamic obstacles** : ajouter/supprimer des obstacles, activer/arrêter les murs mobiles

## Algorithmes
1. **Distance Map (BFS inversé)** : calcule la distance exacte vers la destination, puis descente gloutonne avec backtracking.
2. **Pure Random** : choisit le voisin avec la plus petite valeur aléatoire (0–10), sans carte de distance.

## Contrainte de temps
Si la limite est dépassée → `LOSE: Time limit exceeded.`  
Si la destination est atteinte → `WIN: Destination reached.`
