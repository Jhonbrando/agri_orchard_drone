# Reporte de inspeccion de un arbol (se publica en /agri_orchard/tree_report)
std_msgs/Header header
string tree_id
geometry_msgs/Point position      # posicion del arbol en el mundo (m)
bool fruit_detected               # se vio fruto (naranja) en alguna de las 4 vistas
int32[] fruit_pixels              # pixeles "fruto" en cada vista (-1 = sin imagen)
float32 inspection_time           # segundos dedicados a este arbol
