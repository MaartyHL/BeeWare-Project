# Cible ArUco détectée par la caméra (publié par beeware_vision/vision_bridge_node).
# Toutes les grandeurs en pixels sont exprimées dans l'image de DÉTECTION (pleine résolution).

std_msgs/Header header

int32 id                 # identifiant du marqueur (0 par défaut)
bool visible             # true si le marqueur est actuellement visible

float32 center_x         # centre du marqueur en px (axe x, origine en haut à gauche)
float32 center_y         # centre du marqueur en px (axe y)

float32 err_x            # erreur horizontale en px : center_x - centre_image_x (>0 = marqueur à droite)
float32 err_y            # erreur verticale en px   : center_y - centre_image_y (>0 = marqueur en bas)
float32 err_x_norm       # err_x normalisée dans [-1, 1] (par la demi-largeur de l'image)
float32 err_y_norm       # err_y normalisée dans [-1, 1] (par la demi-hauteur de l'image)

float32 side_px          # longueur d'un côté du marqueur en px (moyenne des 4 côtés)
float32 distance_m       # distance estimée au marqueur en mètres (focale_px * taille_reelle_m / side_px)
