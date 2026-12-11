# Dato ambiental georreferenciado (se publica en /env_data) - US-05
std_msgs/Header header            # frame_id = "world"
geometry_msgs/Point position      # posicion del dron en el mundo (m)
float32 temperature               # grados C
float32 humidity                  # % humedad relativa
float32 ndvi                      # 0.0 a 1.0
string zone_status                # OPTIMO | ESTRES_HIDRICO | SUELO_DESNUDO
