# Estado del detector de obstaculos NO mapeados (publicado en /agri_orchard/obstacle_alert).
# "No mapeado" = punto del LiDAR que no pertenece a ningun arbol del YAML del huerto.
uint8 CLEAR=0
uint8 WARNING=1     # obstaculo en el cono frontal a menos de warn_distance
uint8 CRITICAL=2    # obstaculo en el cono frontal a menos de critical_distance

std_msgs/Header header
uint8 state                         # CLEAR / WARNING / CRITICAL (cono frontal del dron)
float32 front_distance              # distancia minima no mapeada en el cono frontal (m); inf si no hay
float32 nearest_distance            # distancia minima no mapeada en cualquier direccion (m); inf si no hay
float32 nearest_bearing             # rumbo de ese punto en el marco del dron (rad, 0 = frente)
geometry_msgs/Point[] points_world  # puntos no mapeados (marco world, submuestreados)
int32 valid_rays                    # rayos validos usados
int32 invalid_rays                  # rayos descartados (inf / nan / fuera de rango)
